"""TASK-004: S2 (Cartographer 2D SLAM) and S4 (Scout ROS Navigation) orchestration."""
import fcntl
import hashlib
import ipaddress
import json
import math
import os
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace
from typing import Literal, Optional
from uuid import uuid4

import yaml
from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

from .assets import OutputTarget, _allowed_target, _rename_new, _stage_file, canonical_directory, directory_identity, is_inside
from .can_feedback import check_interface
from .config import OutputSettings
from .hardware import SAFETY_DEBOUNCE, CanFeedback, HardwareRuntime, TeleopRequest
from .lidar_network import resolve_lidar_interface
from .session import Cancelled, Session


SCOUT_NODE = "/scout_base_node"


def _valid_pgm(path: Path) -> tuple:
    if not path.is_file():
        raise ValueError(f"地图图像不存在：{path}")
    with path.open("rb") as stream:
        magic = stream.readline(64).strip()
        if magic not in (b"P5", b"P2"):
            raise ValueError("PGM 文件头无效")
        tokens = []
        while len(tokens) < 3:
            line = stream.readline(1024)
            if not line:
                raise ValueError("PGM 尺寸头不完整")
            stripped = line.split(b"#", 1)[0].strip()
            if stripped:
                tokens.extend(stripped.split())
        width, height, maxval = map(int, tokens[:3])
        if width <= 0 or height <= 0 or not (0 < maxval <= 65535):
            raise ValueError("PGM 宽高或像素上限无效")
    return width, height


def validate_2d_map_yaml(workspace: Path, raw_path: str, roots=("data",)) -> dict:
    workspace = workspace.resolve()
    candidate = Path(raw_path)
    if not candidate.is_absolute():
        candidate = workspace / candidate
    resolved_yaml = candidate.resolve()
    allowed_roots = [(workspace / root).resolve() for root in roots]
    if resolved_yaml.suffix.lower() != ".yaml" or not any(is_inside(resolved_yaml, r) for r in allowed_roots):
        raise ValueError("地图 YAML 必须位于允许的 data/ 目录内")
    if not resolved_yaml.is_file():
        raise ValueError(f"地图文件不存在：{raw_path}")
    doc = yaml.safe_load(resolved_yaml.read_text(encoding="utf-8"))
    if not isinstance(doc, dict) or "image" not in doc or "resolution" not in doc or "origin" not in doc:
        raise ValueError("地图 YAML 缺少 image / resolution / origin 字段")
    resolution = float(doc["resolution"])
    origin = doc["origin"]
    if (not math.isfinite(resolution) or resolution <= 0 or not isinstance(origin, list)
            or len(origin) != 3 or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in origin)):
        raise ValueError("地图 YAML 的分辨率或原点无效")
    image_entry = str(doc["image"]).strip()
    if not image_entry or any(ord(c) < 32 for c in image_entry):
        raise ValueError("地图 image 路径无效")
    image_path = Path(image_entry)
    resolved_pgm = (image_path if image_path.is_absolute() else (resolved_yaml.parent / image_path)).resolve()
    if not any(is_inside(resolved_pgm, r) for r in allowed_roots):
        raise ValueError("地图 PGM 超出允许的 data/ 目录")
    width, height = _valid_pgm(resolved_pgm)
    rel_yaml = str(resolved_yaml.relative_to(workspace))
    return {
        "name": resolved_yaml.stem if resolved_yaml.stem != "map" else resolved_yaml.parent.name,
        "yaml_path": str(resolved_yaml),
        "rel_path": rel_yaml,
        "pgm_path": str(resolved_pgm),
        "resolution": round(resolution, 4),
        "size": [width, height],
        "updated_at": round(resolved_yaml.stat().st_mtime, 3),
    }


def scan_2d_maps(workspace: Path, roots=("data",)) -> list:
    workspace = workspace.resolve()
    maps_root = workspace / "data/maps"
    candidates = []
    if maps_root.is_dir():
        for pattern in ("*.yaml", "*/*.yaml", "*/*/*.yaml"):
            candidates.extend(sorted(maps_root.glob(pattern)))
    logs_root = workspace / "data/logs/console"
    if logs_root.is_dir():
        for archive_file in logs_root.glob("*/archive.json"):
            try:
                rec = json.loads(archive_file.read_text(encoding="utf-8"))
                if rec.get("scenario") == "s2" and rec.get("yaml_path"):
                    candidates.append(Path(rec["yaml_path"]))
            except (OSError, ValueError, TypeError):
                continue
    seen = set()
    items = []
    for item in candidates:
        try:
            info = validate_2d_map_yaml(workspace, str(item), roots=roots)
        except (OSError, ValueError, yaml.YAMLError):
            continue
        if info["yaml_path"] in seen:
            continue
        seen.add(info["yaml_path"])
        items.append(info)
    items.sort(key=lambda entry: entry["updated_at"], reverse=True)
    return items


class LidarNetMixin(BaseModel):
    lidar_interface: str = "auto"
    lidar_address: str = "192.168.1.200"
    lidar_host_cidr: str = "192.168.1.102/24"

    @field_validator("lidar_interface")
    @classmethod
    def interface_name(cls, value):
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,14}", value):
            raise ValueError("网卡名称无效")
        return value

    @field_validator("lidar_address")
    @classmethod
    def address(cls, value):
        return str(ipaddress.IPv4Address(value))

    @field_validator("lidar_host_cidr")
    @classmethod
    def host_address(cls, value):
        if "/" not in value:
            raise ValueError("请填写 IPv4 地址及前缀，如 192.168.1.102/24")
        return str(ipaddress.IPv4Interface(value))


class S2Settings(LidarNetMixin):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    use_scout: bool = False
    resolution: float = Field(0.05)
    configuration_basename: Literal["rs_helios_16p_2d.lua"] = "rs_helios_16p_2d.lua"
    lidar_z: float = Field(0.5, ge=0.05, le=2.0)
    save_on_stop: bool = True
    confirm_drive: bool = False
    enable_motion: bool = False
    max_linear: float = Field(0.35, ge=0.05, le=0.50)
    max_angular: float = Field(0.80, ge=0.10, le=1.00)
    output: OutputSettings = Field(default_factory=OutputSettings)

    @field_validator("resolution")
    @classmethod
    def check_resolution(cls, value):
        rounded = round(float(value), 2)
        if rounded not in (0.02, 0.05, 0.10):
            raise ValueError("栅格分辨率仅支持 0.02、0.05 或 0.10 m")
        return rounded


class S4Settings(LidarNetMixin):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    map_file: str = Field("data/maps/occupancy/robot-123-lab/robot-123-lab.yaml", min_length=1, max_length=320)
    initial_pose_x: float = Field(0.0, ge=-500.0, le=500.0)
    initial_pose_y: float = Field(0.0, ge=-500.0, le=500.0)
    initial_pose_a: float = Field(0.0, ge=-3.142, le=3.142)
    lidar_z: float = Field(0.5, ge=0.05, le=2.0)
    min_height: float = Field(0.1, ge=-1.0, le=2.0)
    max_height: float = Field(1.2, ge=-0.5, le=3.0)
    max_vel_x: float = Field(0.2, ge=0.05, le=0.8)
    max_vel_theta: float = Field(0.4, ge=0.1, le=1.5)
    confirm_drive: bool = False
    enable_motion: bool = False
    enable_nav_motion: bool = False
    output: OutputSettings = Field(default_factory=OutputSettings)

    @model_validator(mode="after")
    def check_heights(self):
        if self.min_height >= self.max_height:
            raise ValueError("点云转激光最低高度必须小于最高高度")
        if self.enable_nav_motion:
            raise ValueError("独立下游 ≤300 ms 硬件失联兜底尚未验证，S4 非零实车运动保持禁用")
        return self


class NavControlRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    action: Literal["estop", "reset", "cancel_nav"]
    run_id: str


class NavGoalRequest(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)
    run_id: str
    x: float = Field(ge=-500.0, le=500.0)
    y: float = Field(ge=-500.0, le=500.0)
    yaw: float = Field(0.0, ge=-3.142, le=3.142)


def recent_nav_slam_archives(workspace: Path, roots: tuple = ("data",), limit: int = 10) -> list:
    workspace = workspace.resolve()
    logs_root = workspace / "data/logs/console"
    if not logs_root.is_dir():
        return []
    files = sorted(logs_root.glob("s[24]_*/archive.json"), reverse=True)
    records = []
    for item in files:
        if item.is_symlink() or not item.is_file():
            continue
        try:
            rec = json.loads(item.read_text(encoding="utf-8"))
            manifest = Path(rec["manifest_path"])
            _allowed_target(workspace, canonical_directory(manifest.parent), roots)
            if manifest.is_symlink() or not manifest.is_file():
                continue
            records.append({
                "scenario": rec.get("scenario"),
                "run_id": rec["run_id"],
                "name": rec["name"],
                "status": rec["status"],
                "map_path": rec.get("map_path"),
                "manifest_path": str(manifest),
            })
        except (KeyError, OSError, TypeError, ValueError):
            continue
        if len(records) >= limit:
            break
    return records


def _prepare_output_target(workspace: Path, output: OutputSettings, default_dir: str,
                           roots: tuple, minimum_free_bytes: int) -> OutputTarget:
    workspace = workspace.resolve()
    directory = canonical_directory(workspace / (output.output_dir or default_dir))
    _allowed_target(workspace, directory, roots)
    anchor = next(item for item in (directory, *directory.parents) if item.exists())
    if not anchor.is_dir() or not os.access(anchor, os.W_OK | os.X_OK):
        raise ValueError(f"保存目录不可写：{anchor}")
    if shutil.disk_usage(anchor).free < minimum_free_bytes:
        raise ValueError(f"目标分区剩余空间不足（至少需要 {minimum_free_bytes / 1024 ** 2:.0f} MiB）")
    return OutputTarget(directory, anchor, directory_identity(anchor), minimum_free_bytes)


def _write_scout_launch(path: Path, velocity_topic: str, pub_tf: bool):
    root = ET.Element("launch")
    group = ET.SubElement(root, "group")
    ET.SubElement(group, "remap", {"from": "/cmd_vel", "to": velocity_topic})
    include = ET.SubElement(group, "include", {
        "file": "$(find scout_bringup)/launch/scout_mini_robot_base.launch",
    })
    for name, value in {
        "port_name": "can0",
        "simulated_robot": "false",
        "pub_tf": str(pub_tf).lower(),
    }.items():
        ET.SubElement(include, "arg", {"name": name, "value": value})
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


def write_s2_configs(cfg_dir: Path, settings: S2Settings, velocity_topic: str = ""):
    if settings.use_scout:
        _write_scout_launch(cfg_dir / "scout.launch", velocity_topic, pub_tf=False)
    root = ET.Element("launch")
    ET.SubElement(root, "param", {"name": "use_sim_time", "type": "bool", "value": "false"})
    ET.SubElement(root, "node", {
        "pkg": "tf2_ros",
        "type": "static_transform_publisher",
        "name": "base_link_to_rslidar",
        "args": f"0 0 {settings.lidar_z} 0 0 0 base_link rslidar",
    })
    carto = ET.SubElement(root, "node", {
        "name": "cartographer_node",
        "pkg": "cartographer_ros",
        "type": "cartographer_node",
        "args": ("-configuration_directory $(find cartographer_ros)/configuration_files "
                 f"-configuration_basename {settings.configuration_basename}"),
        "output": "screen",
    })
    ET.SubElement(carto, "remap", {"from": "points2", "to": "/rslidar_points"})
    ET.SubElement(carto, "remap", {"from": "odom", "to": "/odom"})
    ET.SubElement(root, "node", {
        "name": "cartographer_occupancy_grid_node",
        "pkg": "cartographer_ros",
        "type": "cartographer_occupancy_grid_node",
        "args": f"-resolution {settings.resolution}",
        "output": "screen",
    })
    ET.ElementTree(root).write(cfg_dir / "s2_slam.launch", encoding="utf-8", xml_declaration=True)


def write_s4_configs(workspace: Path, cfg_dir: Path, settings: S4Settings,
                     final_velocity_topic: str, nav_velocity_topic: str, resolved_map_yaml: str):
    _write_scout_launch(cfg_dir / "scout.launch", final_velocity_topic, pub_tf=True)
    dwa_override = {
        "DWAPlannerROS": {
            "max_vel_x": settings.max_vel_x,
            "max_vel_trans": settings.max_vel_x,
            "max_vel_theta": settings.max_vel_theta,
            "min_vel_theta": -settings.max_vel_theta,
            "max_in_place_vel_theta": settings.max_vel_theta,
        }
    }
    (cfg_dir / "dwa_override.yaml").write_text(
        yaml.safe_dump(dwa_override, sort_keys=False), encoding="utf-8"
    )
    template = workspace / "src/scout_ros/scout_navigation/launch/simple_navigation.launch"
    tree = ET.parse(template)
    root = tree.getroot()
    for include in list(root.findall("include")):
        root.remove(include)
    for group in list(root.findall("group")):
        root.remove(group)
    arg_overrides = {
        "map_file": resolved_map_yaml,
        "open_rviz": "false",
        "initial_pose_x": str(settings.initial_pose_x),
        "initial_pose_y": str(settings.initial_pose_y),
        "initial_pose_a": str(settings.initial_pose_a),
    }
    for arg in root.findall("arg"):
        name = arg.get("name")
        if name in arg_overrides:
            arg.set("default", arg_overrides[name])
    tf_node = root.find("node[@name='base_link_to_rslidar']")
    if tf_node is None:
        raise ValueError("无法定位 S4 base_link_to_rslidar 节点")
    tf_node.set("args", f"0 0 {settings.lidar_z} 0 0 0 base_link rslidar")

    pcl_node = root.find("node[@name='pointcloud_to_laserscan']")
    if pcl_node is None:
        raise ValueError("无法定位 S4 pointcloud_to_laserscan 节点")
    for param in pcl_node.findall("param"):
        if param.get("name") == "min_height":
            param.set("value", str(settings.min_height))
        elif param.get("name") == "max_height":
            param.set("value", str(settings.max_height))

    move_base = root.find("node[@name='move_base']")
    if move_base is None:
        raise ValueError("无法定位 S4 move_base 节点")
    for remap in move_base.findall("remap"):
        if remap.get("from") == "cmd_vel":
            remap.set("to", nav_velocity_topic)
    ET.SubElement(move_base, "rosparam", {"file": "$(dirname)/dwa_override.yaml", "command": "load"})
    tree.write(cfg_dir / "s4_navigation.launch", encoding="utf-8", xml_declaration=True)


class NavSlamRuntime(HardwareRuntime):
    def __init__(self, workspace: Path):
        super().__init__(workspace)
        # Non-zero navigation motion cannot be unlocked by environment variables alone
        # while independent downstream <=300 ms hardware fallback remains unverified.
        self.nav_motion_window = False

    def check_lidar_network(self, settings: LidarNetMixin):
        host_ip = settings.lidar_host_cidr.split("/", 1)[0]
        route = subprocess.run(
            ["ip", "-4", "-j", "route", "get", settings.lidar_address],
            capture_output=True, text=True, check=True, timeout=2,
        )
        entry, = json.loads(route.stdout)
        interface = resolve_lidar_interface(settings.lidar_interface, settings.lidar_host_cidr)
        if entry.get("dev") != interface or entry.get("prefsrc") != host_ip:
            raise RuntimeError(
                f"雷达需要 {interface} 及源地址 {host_ip}，当前路由 dev={entry.get('dev')} src={entry.get('prefsrc')}")

    def preflight_s2(self, settings: S2Settings):
        try:
            if self.master_online():
                raise RuntimeError("检测到外部 ROS Master，请先在冲突面板确认身份或停止外部会话")
            self.check_lidar_network(settings)
            if settings.use_scout:
                can = self.open_feedback()
                try:
                    deadline = time.monotonic() + 1.5
                    protocol = None
                    while time.monotonic() < deadline:
                        protocol = can.sample()
                        if protocol:
                            break
                        time.sleep(0.02)
                    if not protocol:
                        raise RuntimeError(can.diagnostic or "未收到同一 Scout 协议的新鲜系统及运动反馈")
                finally:
                    can.close()
                return True, f"S2 预检通过（雷达链路就绪，Scout CAN {protocol}）"
            return True, "S2 预检通过（雷达链路与保存目录就绪）"
        except (RuntimeError, OSError, ValueError, subprocess.SubprocessError) as error:
            return False, str(error)

    def preflight_s4(self, settings: S4Settings, roots: tuple):
        try:
            if self.master_online():
                raise RuntimeError("检测到外部 ROS Master，请先在冲突面板确认身份或停止外部会话")
            map_info = validate_2d_map_yaml(self.workspace, settings.map_file, roots=roots)
            self.check_lidar_network(settings)
            can = self.open_feedback()
            try:
                deadline = time.monotonic() + 1.5
                protocol = None
                while time.monotonic() < deadline:
                    protocol = can.sample()
                    if protocol:
                        break
                    time.sleep(0.02)
                if not protocol:
                    raise RuntimeError(can.diagnostic or "未收到同一 Scout 协议的新鲜系统及运动反馈")
            finally:
                can.close()
            return True, f"S4 预检通过（地图 {map_info['name']}，Scout CAN {protocol}）"
        except (RuntimeError, OSError, ValueError, subprocess.SubprocessError, yaml.YAMLError) as error:
            return False, str(error)

    def export_s2_state(self, work_dir: Path, resolution: float, finish_trajectory: bool) -> tuple:
        pbstream = work_dir / "map.pbstream"
        filestem = work_dir / "map"
        env = self.environment(SimpleNamespace())
        if finish_trajectory:
            subprocess.run(
                ["rosservice", "call", "--wait", "/finish_trajectory", "0"],
                cwd=self.workspace, env=env, capture_output=True, text=True, timeout=8,
            )
        write_cmd = [
            sys.executable, "-c",
            ("import rospy, sys; from cartographer_ros_msgs.srv import WriteState; "
             "rospy.wait_for_service('/write_state', timeout=8.0); "
             "resp = rospy.ServiceProxy('/write_state', WriteState)(sys.argv[1], True); "
             "sys.exit(0 if resp.status.code == 0 else 2)"),
            str(pbstream),
        ]
        res = subprocess.run(write_cmd, cwd=self.workspace, env=env, capture_output=True, text=True, timeout=20)
        if res.returncode != 0 or not pbstream.is_file() or pbstream.stat().st_size == 0:
            raise RuntimeError("调用 Cartographer /write_state 导出 pbstream 失败：" + (res.stderr.strip() or res.stdout.strip()))
        conv = subprocess.run(
            ["rosrun", "cartographer_ros", "cartographer_pbstream_to_ros_map",
             f"-pbstream_filename={pbstream}", f"-map_filestem={filestem}", f"-resolution={resolution}"],
            cwd=self.workspace, env=env, capture_output=True, text=True, timeout=30,
        )
        yaml_path = work_dir / "map.yaml"
        pgm_path = work_dir / "map.pgm"
        if conv.returncode != 0 or not yaml_path.is_file() or not pgm_path.is_file():
            raise RuntimeError("pbstream 转换栅格地图失败：" + (conv.stderr.strip() or conv.stdout.strip()))
        return pbstream, pgm_path, yaml_path

    def publish_nav_goal(self, x: float, y: float, yaw: float):
        env = self.environment(SimpleNamespace())
        qz = math.sin(yaw * 0.5)
        qw = math.cos(yaw * 0.5)
        script = (
            "import rospy, sys, time; "
            "from geometry_msgs.msg import PoseStamped; "
            "rospy.init_node('console_nav_goal_sender', anonymous=True, disable_rosout=True); "
            "pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1, latch=True); "
            "deadline = time.monotonic() + 2.0\n"
            "while pub.get_num_connections() == 0 and time.monotonic() < deadline:\n"
            "    time.sleep(0.05)\n"
            "if pub.get_num_connections() == 0:\n"
            "    sys.exit(3)\n"
            "msg = PoseStamped(); "
            "msg.header.stamp = rospy.Time.now(); "
            "msg.header.frame_id = 'map'; "
            "msg.pose.position.x = float(sys.argv[1]); "
            "msg.pose.position.y = float(sys.argv[2]); "
            "msg.pose.orientation.z = float(sys.argv[3]); "
            "msg.pose.orientation.w = float(sys.argv[4]); "
            "pub.publish(msg); "
            "time.sleep(0.08)"
        )
        res = subprocess.run(
            [sys.executable, "-c", script, str(x), str(y), str(qz), str(qw)],
            cwd=self.workspace, env=env, capture_output=True, text=True, timeout=6,
        )
        if res.returncode == 3:
            raise RuntimeError("move_base 尚未订阅 /move_base_simple/goal，无法下发导航目标")
        if res.returncode != 0:
            raise RuntimeError("下发导航目标失败：" + (res.stderr.strip() or res.stdout.strip()))


def publish_s2_archive(source_pbstream: Path, source_pgm: Path, source_yaml: Path,
                       target: OutputTarget, save_id: str, map_name: Optional[str],
                       manifest_base: dict) -> dict:
    if source_pbstream.is_symlink() or not source_pbstream.is_file() or source_pbstream.stat().st_size == 0:
        raise ValueError("pbstream 文件无效或为空")
    width, height = _valid_pgm(source_pgm)
    raw_yaml = yaml.safe_load(source_yaml.read_text(encoding="utf-8"))
    if not isinstance(raw_yaml, dict) or "resolution" not in raw_yaml or "origin" not in raw_yaml:
        raise ValueError("导出的 map.yaml 内容无效")
    # Force pure relative image filename so moved/selected directories always work in map_server.
    raw_yaml["image"] = "map.pgm"

    final_name = f"{map_name}-{save_id}" if map_name else save_id
    stage_name = f".{save_id}.partial"
    descriptor = target.open()
    stage = Path("/proc/self/fd") / str(descriptor) / stage_name
    created = False
    published = False
    try:
        os.mkdir(stage_name, dir_fd=descriptor)
        created = True
        artifacts = [
            dict(_stage_file(source_pbstream, stage / "map.pbstream"), kind="pbstream"),
            dict(_stage_file(source_pgm, stage / "map.pgm"), kind="pgm", size=[width, height]),
        ]
        normalized_yaml = yaml.safe_dump(raw_yaml, sort_keys=False).encode("utf-8")
        yaml_digest = hashlib.sha256(normalized_yaml).hexdigest()
        with (stage / "map.yaml").open("xb") as stream:
            stream.write(normalized_yaml)
            stream.flush()
            os.fsync(stream.fileno())
        artifacts.append({"name": "map.yaml", "bytes": len(normalized_yaml), "sha256": yaml_digest, "kind": "map_yaml"})

        final_dir = target.directory / final_name
        record = {
            "scenario": "s2",
            "run_id": save_id,
            "name": map_name or save_id,
            "status": "saved",
            "map_path": str(final_dir / "map.yaml"),
            "yaml_path": str(final_dir / "map.yaml"),
            "pgm_path": str(final_dir / "map.pgm"),
            "pbstream_path": str(final_dir / "map.pbstream"),
            "manifest_path": str(final_dir / "run_manifest.json"),
        }
        with (stage / "run_manifest.json").open("x", encoding="utf-8") as stream:
            json.dump(dict(manifest_base, **record, schema_version=1, artifacts=artifacts),
                      stream, ensure_ascii=False, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        stage_fd = os.open(stage, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
        try:
            os.fsync(stage_fd)
        finally:
            os.close(stage_fd)
        target.verify(descriptor, check_space=False)
        _rename_new(descriptor, stage_name, final_name)
        published = True
        os.fsync(descriptor)
        return record
    finally:
        if created and not published:
            shutil.rmtree(stage, ignore_errors=True)
        os.close(descriptor)


class NavSlamSession(Session):
    def __init__(self, runtime: NavSlamRuntime, profiles: dict):
        self.profiles = profiles
        super().__init__(runtime, SimpleNamespace(settings=S2Settings(), startup_timeout=35))
        self.active_scenario: Literal["s2", "s4"] = "s2"
        self.s2_settings = S2Settings()
        self.s4_settings = S4Settings()
        self.safety = {}
        self.safety_at = 0.0
        self.can_protocol = None
        self.ipc_dir = None
        self.unhealthy_since = {}
        self.save_count = 0
        self.saved_maps = deque_list = []

    def topic_names(self):
        if self.active_scenario == "s2":
            base = ("/rslidar_points", "/map")
            return ("/odom", *base) if self.s2_settings.use_scout else base
        return ("/odom", "/rslidar_points", "/scan", "/map", "/amcl_pose")

    def snapshot(self):
        with self.lock:
            live = time.monotonic() - self.report_at < 1.5
            topics = self.report.get("topics", {}) if live else {}
            settings_dump = (self.s2_settings.model_dump() if self.active_scenario == "s2"
                             else self.s4_settings.model_dump())
            safety_snap = self.safety.copy() if time.monotonic() - self.safety_at < 0.5 else {}
            return {
                "scenario": self.active_scenario,
                "phase": self.phase,
                "step": self.step,
                "run_id": self.run_id,
                "error": self.error,
                "map_path": self.map_path,
                "manifest_path": self.manifest_path,
                "save_status": self.save_status,
                "topics": {name: topics.get(name, {"hz": None, "age": None, "count": 0, "ready": False})
                           for name in self.topic_names()},
                "tf": live and bool(self.report.get("tf")),
                "rviz": "rviz" in self.children and self.children["rviz"].poll() is None,
                "can_protocol": self.can_protocol,
                "safety": safety_snap,
                "nav_status": self.report.get("nav_status") if live else None,
                "last_goal": getattr(self, "last_goal", None),
                "drive_window": self.runtime.drive_window,
                "motion_window": self.runtime.motion_window,
                "motion_allowed": bool(safety_snap.get("motion_allowed")),
                "nav_motion_window": self.runtime.nav_motion_window,
                "logs": list(self.logs),
                "settings": settings_dump,
                "log_directory": str(self.log_directory or ""),
            }

    def _profile_cfg(self, scenario: str) -> dict:
        return self.profiles[scenario]

    def preflight_s2(self, settings: S2Settings):
        with self.lock:
            if self.worker is not None:
                return False, f"已有 {self.active_scenario.upper()} 会话正在运行"
        cfg = self._profile_cfg("s2")
        try:
            _prepare_output_target(self.workspace, settings.output, cfg["default_output_dir"],
                                   tuple(cfg["allowed_output_roots"]), cfg["minimum_free_bytes"])
        except (OSError, ValueError) as error:
            return False, str(error)
        return self.runtime.preflight_s2(settings)

    def preflight_s4(self, settings: S4Settings):
        with self.lock:
            if self.worker is not None:
                return False, f"已有 {self.active_scenario.upper()} 会话正在运行"
        cfg = self._profile_cfg("s4")
        try:
            _prepare_output_target(self.workspace, settings.output, cfg["default_output_dir"],
                                   tuple(cfg["allowed_output_roots"]), cfg["minimum_free_bytes"])
        except (OSError, ValueError) as error:
            return False, str(error)
        return self.runtime.preflight_s4(settings, tuple(cfg["allowed_output_roots"]))

    def start_s2(self, settings: S2Settings):
        if settings.use_scout and (not self.runtime.drive_window or not settings.confirm_drive):
            raise RuntimeError("S2 启用 Scout 底盘需要车端窗口授权和界面确认")
        if settings.enable_motion and (
                not settings.use_scout or not self.runtime.motion_window or not settings.confirm_drive):
            raise RuntimeError("S2 解锁底盘人工移动需要启用底盘、车端 CONSOLE_SCOUT_MOTION_WINDOW=1 及界面安全确认")
        with self.lock:
            if self.worker is not None:
                raise RuntimeError(f"已有 {self.active_scenario.upper()} 会话")
            self.active_scenario = "s2"
            self.s2_settings = settings
            self._init_session("s2")
            self.worker = threading.Thread(target=self._run_s2, daemon=True, name="s2-session")
            self.worker.start()
            return self.snapshot()

    def start_s4(self, settings: S4Settings):
        if not self.runtime.drive_window or not settings.confirm_drive:
            raise RuntimeError("S4 启动真实 Scout 底盘需要车端窗口授权和界面确认")
        if settings.enable_motion and not self.runtime.motion_window:
            raise RuntimeError("S4 解锁人工底盘移动需要车端开启 CONSOLE_SCOUT_MOTION_WINDOW=1")
        with self.lock:
            if self.worker is not None:
                raise RuntimeError(f"已有 {self.active_scenario.upper()} 会话")
            self.active_scenario = "s4"
            self.s4_settings = settings
            self._init_session("s4")
            self.worker = threading.Thread(target=self._run_s4, daemon=True, name="s4-session")
            self.worker.start()
            return self.snapshot()

    def _init_session(self, scenario: str):
        self.cancel.clear()
        self.logs.clear()
        self.report, self.safety = {}, {}
        self.report_at = self.safety_at = 0.0
        self.unhealthy_since.clear()
        self.can_protocol = self.error = self.map_path = self.manifest_path = None
        self.last_goal = None
        self.save_status = "pending"
        self.save_count = 0
        self.run_id = f"{scenario}_{datetime.now().strftime('%Y%m%d_%H%M%S')}_{uuid4().hex[:8]}"
        self.log_directory = self.workspace / "data/logs/console" / self.run_id
        self.profile.startup_timeout = self._profile_cfg(scenario)["startup_timeout"]
        self.phase, self.step = "PREFLIGHT", "preflight"

    def _add_log(self, name, line):
        if name == "safety" and line.startswith("{"):
            try:
                state = json.loads(line)
            except ValueError:
                pass
            else:
                with self.lock:
                    self.safety = state
                    self.safety_at = time.monotonic()
                    self.can_protocol = state.get("protocol")
                self.changed.set()
                return
        super()._add_log(name, line)

    def _ipc(self, action: str, **params):
        if self.ipc_dir is None:
            raise RuntimeError("当前会话未启用车端速度仲裁器")
        remote = str(self.ipc_dir / "guard")
        address = "\0nav-" + uuid4().hex
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
                channel.bind(address)
                channel.connect(remote)
                channel.settimeout(0.2)
                payload = {"action": action}
                payload.update(params)
                channel.send(json.dumps(payload).encode())
                reply = json.loads(channel.recv(2048))
        except (OSError, ValueError) as error:
            raise RuntimeError("车端安全仲裁器无响应") from error
        if "error" in reply:
            raise RuntimeError(reply["error"])
        return reply

    def teleop(self, request: TeleopRequest):
        with self.lock:
            if request.run_id != self.run_id or self.ipc_dir is None or self.phase != "RUNNING":
                raise RuntimeError("底盘遥控会话不可用，请先等待带底盘的 S2/S4 会话运行就绪")
            if not self.safety.get("motion_allowed"):
                raise RuntimeError("当前会话未解锁非零底盘运动（保持静态零速保护）")
            if self.safety.get("estopped") and request.action != "release":
                raise RuntimeError("当前处于急停锁存状态，请先在车端复位急停")
            params = {}
            if request.action == "drive":
                params = {
                    "lease": request.lease,
                    "challenge": request.challenge,
                    "deadman": request.deadman,
                    "linear": request.linear,
                    "angular": request.angular,
                }
            elif request.action == "release":
                params = {"lease": request.lease}
            reply = self._ipc(request.action, **params)
            if request.action == "acquire":
                self._add_log("safety", "已取得底盘遥控独占租约（250 ms 看门狗保护）")
            elif request.action == "release":
                self._add_log("safety", "已释放底盘遥控租约并归零速度")
            return {"ok": True, **reply, "safety": self.snapshot()["safety"]}

    def control(self, request: NavControlRequest):
        with self.lock:
            if request.run_id != self.run_id or self.ipc_dir is None:
                raise RuntimeError("安全控制会话不匹配或不可用")
            if request.action == "reset" and self.phase != "RUNNING":
                raise RuntimeError("仅运行就绪状态下允许复位急停")
            result = self._ipc(request.action)
            labels = {"estop": "软件急停已锁存并取消导航目标", "reset": "软件急停已复位", "cancel_nav": "已取消当前导航目标"}
            self._add_log("safety", labels[request.action])
            return result

    def send_goal(self, request: NavGoalRequest):
        with self.lock:
            if (self.active_scenario != "s4" or self.phase != "RUNNING"
                    or request.run_id != self.run_id or self.cancel.is_set()):
                raise RuntimeError("仅在 S4 导航运行就绪期间可发送目标点")
            if self.safety.get("estopped"):
                raise RuntimeError("当前处于软件急停锁存状态，请先复位急停后再下发目标")
        self.runtime.publish_nav_goal(request.x, request.y, request.yaw)
        goal_record = {"x": request.x, "y": request.y, "yaw": request.yaw}
        with self.lock:
            self.last_goal = goal_record
        self._add_log("navigation", f"已向 /move_base_simple/goal 下发目标 (x={request.x:.2f}, y={request.y:.2f}, yaw={request.yaw:.2f})，速度仍经车端安全仲裁出口")
        return self.snapshot()

    def global_estop(self):
        with self.lock:
            if self.worker is None or self.ipc_dir is None:
                return False
            try:
                self._ipc("estop")
                self._add_log("safety", "全局急停已触发（零速锁存 + 导航取消）")
                return True
            except RuntimeError:
                return False

    def toggle_rviz(self):
        with self.lock:
            if self.phase != "RUNNING" or self.cancel.is_set():
                raise RuntimeError(f"请先等待 {self.active_scenario.upper()} 运行就绪")
            previous = self.children.get("rviz")
            if previous is not None and previous.poll() is None:
                self._stop_rviz(previous)
            else:
                if not os.environ.get("DISPLAY"):
                    raise RuntimeError("车端控制台未取得 DISPLAY")
                if self.active_scenario == "s2":
                    rviz_cfg = self.workspace / "src/cartographer_ros/src/cartographer_ros/cartographer_ros/configuration_files/demo_2d.rviz"
                else:
                    rviz_cfg = self.workspace / "src/scout_ros/scout_navigation/rviz/navigation.rviz"
                cmd = (["rviz", "-d", str(rviz_cfg), f"__name:={self.active_scenario}_console_rviz"]
                       if rviz_cfg.is_file() else ["rviz", f"__name:={self.active_scenario}_console_rviz"])
                self._start_rviz(cmd)
            return self.snapshot()

    def save_map(self, finish_trajectory: bool = False):
        with self.lock:
            if self.active_scenario != "s2" or (not finish_trajectory and self.phase != "RUNNING"):
                raise RuntimeError("仅在 S2 2D 建图运行期间可一键保存地图")
            settings = self.s2_settings
            run_id = self.run_id
            log_dir = self.log_directory
            self.save_count += 1
            seq = self.save_count
            self.save_status = "saving"
        cfg = self._profile_cfg("s2")
        target = _prepare_output_target(self.workspace, settings.output, cfg["default_output_dir"],
                                        tuple(cfg["allowed_output_roots"]), cfg["minimum_free_bytes"])
        work_dir = log_dir / f"export_{seq}"
        work_dir.mkdir(parents=True, exist_ok=True)
        save_id = f"{run_id}_s{seq}" if not finish_trajectory else run_id
        pbstream, pgm, map_yaml = self.runtime.export_s2_state(work_dir, settings.resolution, finish_trajectory)
        manifest = {
            "started_at": getattr(self, "started_at", None),
            "saved_at": datetime.now().astimezone().isoformat(),
            "settings": settings.model_dump(),
            "log_directory": str(log_dir),
            "finish_trajectory": finish_trajectory,
        }
        record = publish_s2_archive(pbstream, pgm, map_yaml, self._result_target(target, finish_trajectory),
                                    save_id, settings.output.map_name, manifest)
        self._finish_result(record, (pbstream, pgm, map_yaml), allow_defer=finish_trajectory)
        return self.snapshot()

    def _safety_ready(self, connected=False):
        state = self.snapshot()["safety"]
        return bool(state.get("ready")) and (not connected or bool(state.get("driver_connected")))

    def _sustained(self, key: str, healthy: bool) -> bool:
        """Report a loss only after it outlasts SAFETY_DEBOUNCE (absorbs single 200 ms CAN 0x211 jitter)."""
        now = time.monotonic()
        with self.lock:
            if healthy:
                self.unhealthy_since.pop(key, None)
                return False
            since = self.unhealthy_since.setdefault(key, now)
        return now - since >= SAFETY_DEBOUNCE

    def _topics_ready(self, names, need_tf=False):
        snap = self.snapshot()
        return all(snap["topics"].get(n, {}).get("ready") for n in names) and (not need_tf or snap["tf"])

    def _run_s2(self):
        lock_fd = None
        ipc = None
        error = None
        ready = False
        try:
            self.log_directory.mkdir(parents=True)
            lock_fd = self._acquire_workspace_lock()
            cfg = self._profile_cfg("s2")
            _prepare_output_target(self.workspace, self.s2_settings.output, cfg["default_output_dir"],
                                   tuple(cfg["allowed_output_roots"]), cfg["minimum_free_bytes"])
            ok, detail = self.runtime.preflight_s2(self.s2_settings)
            self._add_log("preflight", detail)
            if not ok:
                raise RuntimeError(detail)
            cfg_dir = self.log_directory / "cfg"
            cfg_dir.mkdir()
            vel_topic = ""
            if self.s2_settings.use_scout:
                ipc = tempfile.TemporaryDirectory(prefix="console-s2-drive-")
                self.ipc_dir = Path(ipc.name)
                vel_topic = f"/console_drive/run_{uuid4().hex}/final_velocity"
            write_s2_configs(cfg_dir, self.s2_settings, vel_topic)
            self.started_at = datetime.now().astimezone().isoformat()

            self._stage("master", self.runtime.master_command())
            self._wait_for(self.runtime.master_online, "ROS Master")
            self._stage("probe", [sys.executable, str(Path(__file__).with_name("nav_slam_probe.py")),
                                  "s2", *self.topic_names()])
            if self.s2_settings.use_scout:
                manual_gate = "1" if (self.s2_settings.enable_motion and self.runtime.motion_window) else "0"
                self._stage("safety", [
                    sys.executable, str(Path(__file__).with_name("drive_worker.py")),
                    str(self.ipc_dir / "guard"), vel_topic, SCOUT_NODE, str(os.getpid()),
                    "", "0", str(self.s2_settings.max_linear), str(self.s2_settings.max_angular), manual_gate,
                ])
                self._wait_for(lambda: self._safety_ready(), "车端安全出口和 CAN 反馈")
                self._stage("scout", ["roslaunch", "--required", str(cfg_dir / "scout.launch")])
                self._wait_for(lambda: self._safety_ready(True) and self._topics_ready(("/odom",)), "Scout 底盘轮速")
            self._stage("lidar", ["roslaunch", "--required", "rslidar_sdk", "start.launch"])
            self._wait_for(lambda: self._topics_ready(("/rslidar_points",)), "Helios 雷达点云")
            self._stage("slam", ["roslaunch", "--required", str(cfg_dir / "s2_slam.launch")])
            self._wait_for(lambda: self._topics_ready(("/map",), True), "Cartographer 栅格地图与 TF")
            with self.lock:
                self.phase, self.step = "RUNNING", "slam"
            ready = True
            while not self.cancel.wait(0.2):
                self._check_children()
                if self.s2_settings.use_scout:
                    safety_state = self.snapshot()["safety"]
                    if self._sustained("ready", bool(safety_state.get("ready"))):
                        raise RuntimeError("底盘安全出口或 CAN 反馈持续丢失")
                    if self._sustained("connected", bool(safety_state.get("driver_connected"))):
                        raise RuntimeError("Scout 底盘速度通道连接持续中断")
        except Cancelled:
            pass
        except Exception as failure:
            error = str(failure) or type(failure).__name__
        finally:
            try:
                if ready and error is None and self.s2_settings.save_on_stop:
                    with self.lock:
                        self.phase, self.step = "STOPPING_SAVING", "saving"
                    self.save_map(finish_trajectory=True)
            except Exception as save_error:
                error = f"{error}；{save_error}" if error else str(save_error)
            self._cleanup_children(("rviz", "slam", "lidar", "scout", "safety", "probe", "master"),
                                   ipc, lock_fd, error)

    def _run_s4(self):
        lock_fd = None
        ipc = None
        error = None
        ready = False
        try:
            self.log_directory.mkdir(parents=True)
            lock_fd = self._acquire_workspace_lock()
            cfg = self._profile_cfg("s4")
            roots = tuple(cfg["allowed_output_roots"])
            target = _prepare_output_target(self.workspace, self.s4_settings.output, cfg["default_output_dir"],
                                            roots, cfg["minimum_free_bytes"])
            map_info = validate_2d_map_yaml(self.workspace, self.s4_settings.map_file, roots=roots)
            ok, detail = self.runtime.preflight_s4(self.s4_settings, roots)
            self._add_log("preflight", detail)
            if not ok:
                raise RuntimeError(detail)
            cfg_dir = self.log_directory / "cfg"
            cfg_dir.mkdir()
            ipc = tempfile.TemporaryDirectory(prefix="console-s4-drive-")
            self.ipc_dir = Path(ipc.name)
            run_hex = uuid4().hex
            final_topic = f"/console_drive/run_{run_hex}/final_velocity"
            nav_topic = f"/console_drive/run_{run_hex}/nav_cmd_vel"
            write_s4_configs(self.workspace, cfg_dir, self.s4_settings, final_topic, nav_topic, map_info["yaml_path"])
            self.started_at = datetime.now().astimezone().isoformat()

            self._stage("master", self.runtime.master_command())
            self._wait_for(self.runtime.master_online, "ROS Master")
            self._stage("probe", [sys.executable, str(Path(__file__).with_name("nav_slam_probe.py")),
                                  "s4", "/odom", "/rslidar_points", "/scan", "/map"])
            manual_gate = "1" if (self.s4_settings.enable_motion and self.runtime.motion_window) else "0"
            self._stage("safety", [
                sys.executable, str(Path(__file__).with_name("drive_worker.py")),
                str(self.ipc_dir / "guard"), final_topic, SCOUT_NODE, str(os.getpid()),
                nav_topic, "0", str(self.s4_settings.max_vel_x), str(self.s4_settings.max_vel_theta),
                manual_gate,
            ])
            self._wait_for(lambda: self._safety_ready(), "车端速度仲裁器与 CAN 反馈")
            self._stage("scout", ["roslaunch", "--required", str(cfg_dir / "scout.launch")])
            self._wait_for(lambda: self._safety_ready(True) and self._topics_ready(("/odom",)), "Scout 底盘与唯一速度连接")
            self._stage("lidar", ["roslaunch", "--required", "rslidar_sdk", "start.launch"])
            self._wait_for(lambda: self._topics_ready(("/rslidar_points",)), "Helios 雷达点云")
            self._stage("navigation", ["roslaunch", "--required", str(cfg_dir / "s4_navigation.launch")])
            self._wait_for(lambda: self._topics_ready(("/scan", "/map"), True), "AMCL 定位、激光扫描与导航栈")
            with self.lock:
                self.phase, self.step = "RUNNING", "navigation"
            ready = True
            while not self.cancel.wait(0.2):
                self._check_children()
                safety_state = self.snapshot()["safety"]
                if self._sustained("ready", bool(safety_state.get("ready"))):
                    raise RuntimeError("底盘速度仲裁器或 CAN 反馈持续异常")
                if self._sustained("connected", bool(safety_state.get("driver_connected"))):
                    raise RuntimeError("Scout 底盘速度通道连接持续中断")
        except Cancelled:
            pass
        except Exception as failure:
            error = str(failure) or type(failure).__name__
        finally:
            if ready and error is None:
                try:
                    self._publish_s4_manifest(target, map_info)
                except Exception as mf_error:
                    error = str(mf_error)
            self._cleanup_children(("rviz", "navigation", "lidar", "scout", "safety", "probe", "master"),
                                   ipc, lock_fd, error)

    def _publish_s4_manifest(self, target: OutputTarget, map_info: dict):
        target = self._result_target(target)
        final_name = f"{self.s4_settings.output.map_name}-{self.run_id}" if self.s4_settings.output.map_name else self.run_id
        stage_name = f".{self.run_id}.partial"
        descriptor = target.open()
        stage = Path("/proc/self/fd") / str(descriptor) / stage_name
        created = False
        published = False
        try:
            os.mkdir(stage_name, dir_fd=descriptor)
            created = True
            final_dir = target.directory / final_name
            manifest_path = str(final_dir / "run_manifest.json")
            payload = {
                "schema_version": 1,
                "scenario": "s4",
                "run_id": self.run_id,
                "name": self.s4_settings.output.map_name or self.run_id,
                "status": "saved",
                "started_at": getattr(self, "started_at", None),
                "stopped_at": datetime.now().astimezone().isoformat(),
                "map_used": map_info,
                "map_path": map_info["yaml_path"],
                "settings": self.s4_settings.model_dump(),
                "manifest_path": manifest_path,
                "log_directory": str(self.log_directory),
            }
            with (stage / "run_manifest.json").open("x", encoding="utf-8") as stream:
                json.dump(payload, stream, ensure_ascii=False, indent=2)
                stream.write("\n")
                stream.flush()
                os.fsync(stream.fileno())
            _rename_new(descriptor, stage_name, final_name)
            published = True
            record = {
                "scenario": "s4",
                "run_id": self.run_id,
                "name": self.s4_settings.output.map_name or self.run_id,
                "status": "saved",
                "map_path": map_info["yaml_path"],
                "manifest_path": manifest_path,
            }
            self._finish_result(record)
        finally:
            if created and not published:
                shutil.rmtree(stage, ignore_errors=True)
            os.close(descriptor)

    def _acquire_workspace_lock(self) -> int:
        lock_path = self.workspace / "data/logs/fastlio2/start.lock"
        lock_path.parent.mkdir(parents=True, exist_ok=True)
        fd = os.open(str(lock_path), os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o664)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return fd
        except BlockingIOError as conflict:
            os.close(fd)
            raise RuntimeError("已有会话持有工作区共享资源锁") from conflict

    def _stage(self, name: str, command: list):
        self._check_children()
        with self.lock:
            self.phase, self.step = "STARTING", name
        self._spawn(name, command)

    def _cleanup_children(self, order: tuple, ipc, lock_fd, error):
        with self.lock:
            self.phase, self.step = "STOPPING_SAVING", "stopping"
            if self.ipc_dir is not None and "scout" in self.children:
                try:
                    self._ipc("estop")
                except RuntimeError:
                    pass
            self.ipc_dir = None
        failures = []
        for name in order:
            child = self.children.get(name)
            if child is not None:
                try:
                    if not self._terminate(child, 5, name not in {"rviz", "safety", "probe"}):
                        failures.append(name)
                except OSError as failure:
                    failures.append(f"{name} ({failure})")
        if ipc is not None:
            ipc.cleanup()
        if lock_fd is not None:
            os.close(lock_fd)
        if failures:
            error = (f"{error}；" if error else "") + "进程未确认退出：" + ", ".join(failures)
        with self.lock:
            self.children.clear()
            self.phase, self.step = ("ERROR" if error else "IDLE"), None
            self.error = error
            if error:
                self.save_status = "failed"
            elif self.save_status == "pending":
                self.save_status = "cancelled"
            self.can_protocol = None
            self.safety_at = self.report_at = 0.0
            self.unhealthy_since.clear()
            self.worker = None
            if error:
                self._add_log("console", error)
