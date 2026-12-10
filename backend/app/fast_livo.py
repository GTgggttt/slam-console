"""S7: FAST-LIVO2 pure LIO (Helios-16P + HI12H3, native /rslidar_points, no adapter)."""
import fcntl
import ipaddress
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET
import xmlrpc.client
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace
from typing import Optional
from uuid import uuid4

import yaml
from pydantic import BaseModel, ConfigDict, Field, StrictInt, field_validator, model_validator

from .assets import (
    OutputTarget, PreviousPcd, _allowed_target, _reject_previous_pcd_copy,
    _rename_new, _stage_file, binary_pcd_points, canonical_directory, directory_identity,
)
from .config import OutputSettings
from .fast_livo_probe import (
    LIVO_MINIMUM_HZ, livo_publishers, mapping_node_name, pid_belongs_to_process_tree, read_proc_stat,
)
from .nav_slam import _prepare_output_target
from .runtime import Runtime, TimedTransport
from .session import Cancelled, Session


LIVO_STAGES = (
    ("lidar", ("/rslidar_points",)),
    ("imu", ("/imu/data",)),
    ("mapping", ("/fast_livo2/odometry", "/fast_livo2/cloud_registered")),
)

TOPIC_STAGE_OWNER = {
    "/rslidar_points": "lidar",
    "/imu/data": "imu",
    "/fast_livo2/odometry": "mapping",
    "/fast_livo2/cloud_registered": "mapping",
}


class S7Settings(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    imu_port: str = "/dev/ttyUSB0"
    imu_baudrate: StrictInt = 115200
    lidar_interface: str = "auto"
    lidar_address: str = "192.168.1.200"
    lidar_host_cidr: str = "192.168.1.102/24"
    voxel_size: float = Field(0.5, ge=0.05, le=1.5)
    filter_size_surf: float = Field(0.15, ge=0.05, le=1.0)
    point_filter_num: StrictInt = Field(2, ge=1, le=8)
    blind: float = Field(0.5, ge=0.05, le=5.0)
    filter_size_pcd: float = Field(0.15, ge=0.05, le=1.0)
    save_pcd: bool = Field(True, strict=True)
    save_pose: bool = Field(True, strict=True)
    output: OutputSettings = Field(default_factory=OutputSettings)

    @field_validator("imu_port")
    @classmethod
    def serial_path(cls, value):
        if not re.fullmatch(
            r"/dev/(?:tty(?:USB|ACM|S)[0-9]+|serial/by-id/[A-Za-z0-9_.:+-]+)", value
        ) or Path(value).name in {".", ".."}:
            raise ValueError("请选择 /dev 下的串口设备")
        return value

    @field_validator("imu_baudrate")
    @classmethod
    def baudrate(cls, value):
        if not 1 <= value <= 4_000_000:
            raise ValueError("波特率须在 1 到 4000000 之间")
        return value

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


@dataclass(frozen=True)
class PreparedLivoOutputs:
    pcd_dir_identity: tuple
    result_dir_identity: tuple
    previous_pcds: tuple


def livo_paths(workspace: Path):
    pkg = workspace / "src/FAST-LIVO2"
    return pkg, pkg / "Log/pcd", pkg / "Log/result"


def preserve_livo_previous(workspace: Path, run_id: str) -> PreparedLivoOutputs:
    _, pcd_dir, result_dir = livo_paths(workspace)
    pcd_id = directory_identity(pcd_dir)
    res_id = directory_identity(result_dir)
    previous_pcds = []
    backup_base = workspace / "data/maps/fast_livo2" / f"{run_id}_before_start"

    pcd_candidates = [
        *sorted(pcd_dir.glob("*.pcd")),
        *([pcd_dir / "lidar_poses.txt"] if (pcd_dir / "lidar_poses.txt").exists() or (pcd_dir / "lidar_poses.txt").is_symlink() else []),
    ]
    result_candidates = [
        item for item in sorted(result_dir.glob("*.txt"))
    ]

    if pcd_candidates or result_candidates:
        backup_base.mkdir(parents=True, exist_ok=True)
        for path in (*pcd_candidates, *result_candidates):
            if path.is_symlink() or not path.is_file():
                raise ValueError(f"FAST-LIVO2 输出目录存在非常规历史文件：{path}")
            dest = backup_base / path.name
            if dest.exists():
                dest = backup_base / f"{path.parent.name}_{path.name}"
            shutil.move(str(path), str(dest))
            if path.suffix == ".pcd":
                info = dest.stat()
                previous_pcds.append(PreviousPcd(dest, (info.st_dev, info.st_ino), info.st_size))

    if os.path.lexists(pcd_dir / "all_raw_points.pcd"):
        raise ValueError("隔离历史产物后 all_raw_points.pcd 仍存在")
    livo_maps_root = workspace / "data/maps/fast_livo2"
    if livo_maps_root.is_dir():
        seen_paths = {p.path for p in previous_pcds}
        for hist in sorted(livo_maps_root.glob("*_before_start/*.pcd")):
            if hist.is_file() and not hist.is_symlink() and hist not in seen_paths:
                info = hist.stat()
                previous_pcds.append(PreviousPcd(hist, (info.st_dev, info.st_ino), info.st_size))
    return PreparedLivoOutputs(pcd_id, res_id, tuple(previous_pcds))


def write_livo_configs(workspace: Path, cfg_dir: Path, settings: S7Settings, run_id: str) -> dict:
    pkg, _, _ = livo_paths(workspace)
    lio_yaml_src = pkg / "config/helios16_hi12h3_lio.yaml"
    cam_yaml_src = pkg / "config/camera_zed2i_rectified.yaml"
    lidar_yaml_src = pkg / "config/rslidar_helios16.yaml"
    launch_src = pkg / "launch/mapping_helios16_hi12h3.launch"

    for required in (lio_yaml_src, cam_yaml_src, lidar_yaml_src, launch_src):
        if not required.is_file():
            raise ValueError(f"缺少 FAST-LIVO2 必需配置文件：{required}")

    config = yaml.safe_load(lio_yaml_src.read_text(encoding="utf-8"))
    config.setdefault("common", {}).update({
        "lid_topic": "/rslidar_points",
        "imu_topic": "/imu/data",
        "img_en": 0,
        "lidar_en": 1,
    })
    config.setdefault("lio", {})["voxel_size"] = settings.voxel_size
    config.setdefault("preprocess", {}).update({
        "filter_size_surf": settings.filter_size_surf,
        "point_filter_num": settings.point_filter_num,
        "blind": settings.blind,
    })
    config.setdefault("pcd_save", {}).update({
        "pcd_save_en": settings.save_pcd,
        "interval": -1,
        "filter_size_pcd": settings.filter_size_pcd,
    })
    config.setdefault("evo", {}).update({
        "seq_name": run_id,
        "pose_output_en": settings.save_pose,
    })
    (cfg_dir / "livo_params.yaml").write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")

    # Dedicated rslidar_sdk launch using FAST-LIVO2's rslidar_helios16.yaml (native XYZIRT, no adapter).
    lidar_root = ET.Element("launch")
    lidar_node = ET.SubElement(lidar_root, "node", {
        "pkg": "rslidar_sdk",
        "type": "rslidar_sdk_node",
        "name": "rslidar_sdk_node",
        "output": "screen",
        "required": "true",
    })
    ET.SubElement(lidar_node, "param", {"name": "config_path", "value": str(lidar_yaml_src)})
    ET.ElementTree(lidar_root).write(cfg_dir / "livo_lidar.launch", encoding="utf-8", xml_declaration=True)

    # Mapping launch preserving upstream camera_config load (required by LIVMapper even when img_en=0).
    tree = ET.parse(launch_src)
    root = tree.getroot()
    arg_overrides = {
        "namespace": "fast_livo2",
        "visual_enabled": "false",
        "rviz": "false",
        "lid_topic": "/rslidar_points",
        "imu_topic": "/imu/data",
        "config": "$(dirname)/livo_params.yaml",
        "camera_config": str(cam_yaml_src),
        "pcd_save": str(settings.save_pcd).lower(),
        "pose_output": str(settings.save_pose).lower(),
    }
    for arg in root.findall("arg"):
        name = arg.get("name")
        if name in arg_overrides:
            arg.set("default", arg_overrides[name])
    group = root.find("group[@ns='$(arg namespace)']")
    mapper = group.find("node[@name='laserMapping']")
    mapper.set("name", mapping_node_name(run_id))
    camera = mapper.find("rosparam[@file='$(arg camera_config)']")
    mapper.remove(camera)
    camera.set("ns", "laserMapping")
    group.insert(list(group).index(mapper), camera)
    tree.write(cfg_dir / "livo_mapping.launch", encoding="utf-8", xml_declaration=True)

    # On-demand RViz launch with matching /fast_livo2 namespace topic remaps.
    rviz_root = ET.Element("launch")
    group = ET.SubElement(rviz_root, "group", {"ns": "fast_livo2"})
    rviz_cfg = pkg / "rviz_cfg/fast_livo2.rviz"
    rviz_node = ET.SubElement(group, "node", {
        "pkg": "rviz",
        "type": "rviz",
        "name": "s7_console_rviz",
        "args": f"-d {rviz_cfg}" if rviz_cfg.is_file() else "",
        "output": "screen",
    })
    for src_t, dst_t in (
        ("/cloud_registered", "cloud_registered"),
        ("/aft_mapped_to_init", "odometry"),
        ("/path", "path"),
        ("/cloud_effected", "cloud_effected"),
        ("/Laser_map", "map"),
        ("/rgb_img", "rgb_img"),
    ):
        ET.SubElement(rviz_node, "remap", {"from": src_t, "to": dst_t})
    ET.ElementTree(rviz_root).write(cfg_dir / "livo_rviz.launch", encoding="utf-8", xml_declaration=True)
    return config


def archive_livo_run(workspace: Path, run_id: str, settings: S7Settings,
                     target: OutputTarget, prepared: PreparedLivoOutputs, manifest_base: dict):
    _, pcd_dir, result_dir = livo_paths(workspace)
    if directory_identity(pcd_dir) != prepared.pcd_dir_identity or directory_identity(result_dir) != prepared.result_dir_identity:
        raise ValueError("FAST-LIVO2 输出目录在本轮运行中发生变化")

    raw_pcd = pcd_dir / "all_raw_points.pcd"
    lidar_poses = pcd_dir / "lidar_poses.txt"
    evo_pose = result_dir / f"{run_id}.txt"

    if not settings.save_pcd and (raw_pcd.exists() or raw_pcd.is_symlink()):
        raise ValueError("本轮关闭了 PCD 保存，但算法仍生成了 all_raw_points.pcd")

    if settings.save_pcd:
        if raw_pcd.is_symlink() or not raw_pcd.is_file():
            raise ValueError("本轮没有生成 all_raw_points.pcd")
        points = binary_pcd_points(raw_pcd)
        raw_id = directory_identity(raw_pcd)
        for prev in prepared.previous_pcds:
            if raw_id == prev.identity:
                raise ValueError(f"拒绝归档：all_raw_points.pcd 是已隔离的前轮旧文件（{prev.path}）")
    else:
        points = 0
        raw_id = None

    final_name = f"{settings.output.map_name}-{run_id}" if settings.output.map_name else run_id
    stage_name = f".{run_id}.partial"
    descriptor = target.open()
    stage = Path("/proc/self/fd") / str(descriptor) / stage_name
    created = False
    published = False
    originals = []
    artifacts = []
    warnings = []
    try:
        os.mkdir(stage_name, dir_fd=descriptor)
        created = True
        if settings.save_pcd:
            pcd_art = _stage_file(raw_pcd, stage / raw_pcd.name)
            if directory_identity(raw_pcd) != raw_id:
                raise ValueError("归档时 all_raw_points.pcd 来源发生变化")
            _reject_previous_pcd_copy(pcd_art, prepared.previous_pcds)
            if binary_pcd_points(stage / raw_pcd.name) != points:
                raise ValueError("归档后 PCD 点数不一致")
            artifacts.append(dict(pcd_art, kind="pcd", points=points))
            originals.append(raw_pcd)
            if lidar_poses.is_file() and not lidar_poses.is_symlink() and lidar_poses.stat().st_size > 0:
                artifacts.append(dict(_stage_file(lidar_poses, stage / lidar_poses.name), kind="lidar_poses"))
                originals.append(lidar_poses)

        pose_status = "disabled"
        if settings.save_pose:
            if evo_pose.is_file() and not evo_pose.is_symlink() and evo_pose.stat().st_size > 0:
                artifacts.append(dict(_stage_file(evo_pose, stage / evo_pose.name), kind="evo_trajectory"))
                originals.append(evo_pose)
                pose_status = "saved"
            else:
                pose_status = "missing"
                warnings.append("本轮启用了轨迹输出，但未生成非空 evo 轨迹文件")

        final_dir = target.directory / final_name
        primary_path = (str(final_dir / raw_pcd.name) if settings.save_pcd
                        else (str(final_dir / evo_pose.name) if pose_status == "saved" else None))
        record = {
            "scenario": "s7",
            "run_id": run_id,
            "name": settings.output.map_name or run_id,
            "status": "saved" if settings.save_pcd else "skipped",
            "map_path": primary_path,
            "manifest_path": str(final_dir / "run_manifest.json"),
        }
        with (stage / "run_manifest.json").open("x", encoding="utf-8") as stream:
            json.dump(
                dict(manifest_base, **record, schema_version=1, artifacts=artifacts, pose_status=pose_status),
                stream, ensure_ascii=False, indent=2,
            )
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
        for orig in originals:
            try:
                orig.unlink()
            except OSError as error:
                warnings.append(f"已归档，源目录原件保留：{error}")
        return record, warnings
    finally:
        if created and not published:
            shutil.rmtree(stage, ignore_errors=True)
        os.close(descriptor)


def recent_livo_archives(workspace: Path, roots: tuple = ("data",), limit: int = 10) -> list:
    workspace = workspace.resolve()
    logs_root = workspace / "data/logs/console"
    if not logs_root.is_dir():
        return []
    records = []
    for item in sorted(logs_root.glob("s7_*/archive.json"), reverse=True):
        if item.is_symlink() or not item.is_file():
            continue
        try:
            rec = json.loads(item.read_text(encoding="utf-8"))
            manifest = Path(rec["manifest_path"])
            _allowed_target(workspace, canonical_directory(manifest.parent), roots)
            if manifest.is_symlink() or not manifest.is_file():
                continue
            records.append({
                "scenario": "s7",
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


class FastLivoRuntime(Runtime):
    def master_pid(self):
        try:
            with xmlrpc.client.ServerProxy(self.master_uri, transport=TimedTransport()) as master:
                code, _, pid = master.getPid("/s7_console")
            return pid if code == 1 and type(pid) is int else None
        except (OSError, ValueError, xmlrpc.client.Error):
            return None

    def stage_identity(self, pid: int):
        info = read_proc_stat(pid)
        if info is None or info["state"] == "Z":
            return None
        return info["pid"], info["starttime"]

    def owns_publisher_pid(self, pub_pid, pub_starttime, stage_pid: int, stage_starttime: int) -> bool:
        return pid_belongs_to_process_tree(
            pub_pid, stage_pid, stage_starttime, pub_starttime=pub_starttime
        )

    def preflight(self, settings: S7Settings):
        pkg, pcd_dir, result_dir = livo_paths(self.workspace)
        try:
            if self.master_online():
                return False, "检测到外部 ROS Master，请先在冲突面板确认身份或停止外部会话"
            for directory in (self.workspace / "data", pkg):
                if not directory.is_dir():
                    return False, f"{directory} 不存在"
                free = shutil.disk_usage(directory).free
                if free < self.minimum_free_bytes:
                    return False, f"{directory} 可用空间不足（至少需要 {self.minimum_free_bytes / 1024 ** 3:.1f} GiB）"
            for sub in (pcd_dir, result_dir):
                if not sub.is_dir() or not os.access(sub, os.W_OK):
                    return False, f"{sub} 不存在或不可写"
            for cfg in (
                pkg / "launch/mapping_helios16_hi12h3.launch",
                pkg / "config/helios16_hi12h3_lio.yaml",
                pkg / "config/camera_zed2i_rectified.yaml",
                pkg / "config/rslidar_helios16.yaml",
            ):
                if not cfg.is_file():
                    return False, f"缺少 FAST-LIVO2 配置依赖：{cfg.name}"
            result = subprocess.run(
                ["bash", str(self.workspace / "scripts/start_fastlio2.sh"), "--check",
                 "--no-rviz", "--port", settings.imu_port, "--baudrate", str(settings.imu_baudrate)],
                cwd=self.workspace, env=self.environment(settings), stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace", timeout=25,
            )
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
            return False, f"FAST-LIVO2 预检未完成：{error}"
        return result.returncode == 0, result.stdout.strip()

    def prepare_livo_config(self, cfg_dir: Path, settings: S7Settings, run_id: str) -> dict:
        return write_livo_configs(self.workspace, cfg_dir, settings, run_id)

    def livo_stage_commands(self, settings: S7Settings, cfg_dir: Path) -> dict:
        return {
            "probe": [sys.executable, str(Path(__file__).with_name("fast_livo_probe.py")),
                      cfg_dir.parent.name],
            "lidar": ["roslaunch", "--required", str(cfg_dir / "livo_lidar.launch")],
            "imu": ["roslaunch", "--required", "hipnuc_imu", "serial.launch",
                    "port:=" + settings.imu_port, "baudrate:=" + str(settings.imu_baudrate),
                    "frame_id:=imu_link"],
            "mapping": ["roslaunch", "--required", "--sigint-timeout=120", "--sigterm-timeout=5",
                        str(cfg_dir / "livo_mapping.launch")],
        }

    def livo_rviz_command(self, cfg_dir: Path):
        if not os.environ.get("DISPLAY"):
            raise RuntimeError("车端控制台未取得 DISPLAY")
        launch = cfg_dir / "livo_rviz.launch"
        if not launch.is_file():
            raise RuntimeError("本轮 FAST-LIVO2 RViz 配置不存在")
        return ["roslaunch", str(launch)]


class FastLivoSession(Session):
    def __init__(self, runtime: FastLivoRuntime, profile_dict: dict, mapping_stop_timeout: int = 122):
        self.profile_dict = profile_dict
        self.active_scenario = "s7"
        self.stage_meta = {}
        default_settings = S7Settings(**profile_dict.get("settings", {}))
        super().__init__(
            runtime,
            SimpleNamespace(
                settings=default_settings,
                startup_timeout=profile_dict.get("startup_timeout", 45),
                minimum_free_bytes=profile_dict.get("minimum_free_bytes", 2 * 1024 ** 3),
                allowed_output_roots=tuple(profile_dict.get("allowed_output_roots", ("data",))),
            ),
            mapping_stop_timeout=mapping_stop_timeout,
        )

    def _topic_owned_metric(self, topic: str, raw_topics: dict, live: bool) -> dict:
        default_metric = {"hz": None, "age": None, "count": 0, "ready": False}
        if not live:
            return default_metric
        stage_name = TOPIC_STAGE_OWNER.get(topic)
        meta = self.stage_meta.get(stage_name)
        child = self.children.get(stage_name)
        entry = raw_topics.get(topic)
        if not meta or child is None or child.poll() is not None or not isinstance(entry, dict):
            return default_metric
        first_sample_at = entry.get("first_sample_at")
        last_sample_at = entry.get("last_sample_at")
        if (entry.get("publisher") != self.publishers[topic]
                or type(first_sample_at) not in (int, float)
                or type(last_sample_at) not in (int, float)
                or not meta["spawned_at"] <= first_sample_at <= last_sample_at <= self.report_at
                or time.monotonic() - last_sample_at > 1.0):
            return default_metric
        if not self.runtime.owns_publisher_pid(
            entry.get("publisher_pid"), entry.get("publisher_starttime"),
            meta["pid"], meta["starttime"],
        ):
            return default_metric
        return {
            "hz": entry.get("hz"),
            "age": entry.get("age"),
            "count": entry.get("count", 0),
            "ready": bool(entry.get("ready")) and int(entry.get("seq", 0)) >= 3,
        }

    def _tf_owned_ready(self, live: bool) -> bool:
        if not live or not self.report.get("tf"):
            return False
        meta = self.stage_meta.get("mapping")
        child = self.children.get("mapping")
        sample_at = self.report.get("tf_sample_at")
        if (not meta or child is None or child.poll() is not None
                or self.report.get("tf_publisher") != self.publishers["/fast_livo2/odometry"]
                or type(sample_at) not in (int, float)
                or not meta["spawned_at"] <= sample_at <= self.report_at
                or time.monotonic() - sample_at > 1.0):
            return False
        if int(self.report.get("tf_seq", 0)) < 1:
            return False
        return self.runtime.owns_publisher_pid(
            self.report.get("tf_publisher_pid"),
            self.report.get("tf_publisher_starttime"),
            meta["pid"],
            meta["starttime"],
        )

    def _check_children(self):
        super()._check_children()
        with self.lock:
            fault = self.report.get("fault") if self.report.get("run_id") == self.run_id else None
        if fault:
            raise RuntimeError(fault)

    def _stage_ready(self, name: str, topics: tuple) -> bool:
        with self.lock:
            snap = self.snapshot()
            if not all(snap["topics"][topic]["ready"] for topic in topics):
                return False
            if name == "mapping":
                if not snap["tf"]:
                    return False
                if not (snap["topics"]["/rslidar_points"]["ready"]
                        and snap["topics"]["/imu/data"]["ready"]):
                    return False
                raw_topics = self.report.get("topics", {})
                mapping_sources = [
                    (raw_topics[topic]["publisher_pid"], raw_topics[topic]["publisher_starttime"])
                    for topic in topics
                ]
                mapping_sources.append((self.report["tf_publisher_pid"],
                                        self.report["tf_publisher_starttime"]))
                if len(set(mapping_sources)) != 1:
                    return False
            return True

    def _enter_running(self, topics: tuple) -> bool:
        with self.lock:
            self._check_children()
            if not self._stage_ready("mapping", topics):
                return False
            self.phase, self.step = "RUNNING", "mapping"
            return True

    def snapshot(self):
        with self.lock:
            live = (time.monotonic() - self.report_at < 1.5
                    and self.report.get("run_id") == self.run_id
                    and not self.report.get("fault"))
            raw_topics = self.report.get("topics", {}) if live else {}
            return {
                "scenario": "s7",
                "phase": self.phase,
                "step": self.step,
                "run_id": self.run_id,
                "error": self.error,
                "map_path": self.map_path,
                "manifest_path": self.manifest_path,
                "save_status": self.save_status,
                "topics": {topic: self._topic_owned_metric(topic, raw_topics, live)
                           for topic in LIVO_MINIMUM_HZ},
                "tf": self._tf_owned_ready(live),
                "rviz": "rviz" in self.children and self.children["rviz"].poll() is None,
                "logs": list(self.logs),
                "settings": self.settings.model_dump(),
                "log_directory": str(self.log_directory or ""),
            }

    def preflight(self, settings: S7Settings):
        with self.lock:
            if self.worker is not None:
                return False, "已有 S7 FAST-LIVO2 会话，请先停止"
        try:
            _prepare_output_target(
                self.workspace, settings.output, self.profile_dict.get("default_output_dir", "data/maps/fast_livo2"),
                self.profile.allowed_output_roots, self.profile.minimum_free_bytes,
            )
        except (OSError, ValueError) as error:
            return False, str(error)
        return self.runtime.preflight(settings)

    def start(self, settings: S7Settings):
        with self.lock:
            if self.worker is not None:
                raise RuntimeError("已有 S7 FAST-LIVO2 会话")
            self.cancel.clear()
            self.logs.clear()
            self.stage_meta.clear()
            self.report = {}
            self.report_at = 0.0
            self.settings = settings
            self.run_id = f"s7_{datetime.now().strftime('%Y%m%d_%H%M%S')}_{uuid4().hex[:8]}"
            self.publishers = livo_publishers(self.run_id)
            self.log_directory = self.workspace / "data/logs/console" / self.run_id
            self.error = self.map_path = self.manifest_path = None
            self.save_status = "pending"
            self.clock_events.clear()
            self.phase, self.step = "PREFLIGHT", "preflight"
            self.worker = threading.Thread(target=self._run_livo, name="s7-session", daemon=True)
            self.worker.start()
            return self.snapshot()

    def toggle_rviz(self):
        with self.lock:
            if self.phase != "RUNNING" or self.cancel.is_set():
                raise RuntimeError("请先等待 S7 FAST-LIVO2 运行就绪")
            previous = self.children.get("rviz")
            if previous is not None and previous.poll() is None:
                self._stop_rviz(previous)
            else:
                self._start_rviz(self.runtime.livo_rviz_command(self.log_directory / "cfg"))
            return self.snapshot()

    def _run_livo(self):
        error = None
        lock_fd = None
        ready = False
        try:
            self.log_directory.mkdir(parents=True)
            lock_path = self.workspace / "data/logs/fastlio2/start.lock"
            lock_path.parent.mkdir(parents=True, exist_ok=True)
            lock_fd = os.open(str(lock_path), os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o664)
            try:
                fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as conflict:
                raise RuntimeError("已有会话持有工作区共享资源锁") from conflict
            self._check_children()
            target = _prepare_output_target(
                self.workspace, self.settings.output,
                self.profile_dict.get("default_output_dir", "data/maps/fast_livo2"),
                self.profile.allowed_output_roots, self.profile.minimum_free_bytes,
            )
            ok, detail = self.runtime.preflight(self.settings)
            self._add_log("preflight", detail)
            (self.log_directory / "preflight.log").write_text(detail + "\n", encoding="utf-8")
            if not ok:
                raise RuntimeError(detail or "S7 预检失败")
            cfg_dir = self.log_directory / "cfg"
            cfg_dir.mkdir()
            effective_params = self.runtime.prepare_livo_config(cfg_dir, self.settings, self.run_id)
            self.started_at = datetime.now().astimezone().isoformat()

            commands = self.runtime.livo_stage_commands(self.settings, cfg_dir)
            if self.runtime.master_online():
                raise RuntimeError("检测到外部 ROS Master，请先在冲突面板确认身份或停止外部会话")
            master = self._spawn("master", self.runtime.master_command())
            identity = self.runtime.stage_identity(master.pid)
            if identity is None:
                raise RuntimeError("无法确认本轮 ROS Master 进程身份")

            def master_ready():
                pid = self.runtime.master_pid()
                if pid is None:
                    return False
                current = self.runtime.stage_identity(pid)
                if current is None or not self.runtime.owns_publisher_pid(*current, *identity):
                    raise RuntimeError("检测到非本轮 ROS Master，停止启动")
                return True

            self._wait_for(master_ready, "本轮 ROS Master")
            self._check_children()
            self._spawn("probe", commands["probe"])
            for name, topics in LIVO_STAGES:
                with self.lock:
                    self._check_children()
                    self.phase, self.step = "STARTING", name
                if name == "mapping":
                    prepared = preserve_livo_previous(self.workspace, self.run_id)
                self._check_children()
                spawned_at = time.monotonic()
                child = self._spawn(name, commands[name])
                ident = self.runtime.stage_identity(child.pid)
                if ident is None:
                    raise RuntimeError(f"{name} 启动后立即退出或无法确认进程身份")
                with self.lock:
                    self.stage_meta[name] = {
                        "pid": ident[0],
                        "starttime": ident[1],
                        "spawned_at": spawned_at,
                    }
                if name == "mapping":
                    self._wait_for(lambda: self._enter_running(topics), "本轮 FAST-LIVO2 话题和 TF")
                else:
                    self._wait_for(lambda: self._stage_ready(name, topics), "、".join(topics))
            ready = True
            while not self.cancel.wait(0.25):
                self._check_children()
        except Cancelled:
            pass
        except Exception as failure:
            error = str(failure) or type(failure).__name__
        finally:
            try:
                self._shutdown_livo(ready and error is None, target if ready else None,
                                    prepared if ready else None, effective_params if ready else None)
            except Exception as failure:
                detail = str(failure) or type(failure).__name__
                error = f"{error}；{detail}" if error else detail
            finally:
                if lock_fd is not None:
                    os.close(lock_fd)
                with self.lock:
                    self.phase = "ERROR" if error else "IDLE"
                    self.step = None
                    self.error = error
                    if error:
                        self.save_status = "failed"
                    elif self.save_status == "pending":
                        self.save_status = "cancelled"
                    self.stage_meta.clear()
                    self.report = {}
                    self.report_at = 0.0
                    self.worker = None
                    if error:
                        self._add_log("console", error)

    def _shutdown_livo(self, should_archive: bool, target, prepared, effective_params):
        with self.lock:
            self.phase, self.step = "STOPPING_SAVING", "stopping"
        failures = []
        for name in ("rviz", "mapping", "imu", "lidar", "probe", "master"):
            with self.lock:
                child = self.children.get(name)
            if child is None:
                continue
            if name == "mapping" and should_archive and self.settings.save_pcd:
                with self.lock:
                    self.step, self.save_status = "saving", "saving"
            timeout = self.mapping_stop_timeout if name == "mapping" else 10
            try:
                if not self._terminate(child, timeout, name in ("master", "lidar", "imu", "mapping", "rviz")):
                    failures.append(f"{name} 正常停止超时")
                elif name == "mapping" and should_archive and child.returncode not in (0, None):
                    failures.append(f"mapping 停止退出码异常（{child.returncode}）")
            except (OSError, subprocess.SubprocessError) as error:
                failures.append(f"{name} 停止失败：{error}")
            finally:
                with self.lock:
                    self.children.pop(name, None)
        if failures:
            raise RuntimeError("；".join(failures))
        if should_archive:
            with self.lock:
                self.step = "archiving"
                manifest = {
                    "scenario": "s7",
                    "mode": "lio_only",
                    "started_at": self.started_at,
                    "stopped_at": datetime.now().astimezone().isoformat(),
                    "settings": self.settings.model_dump(),
                    "effective_params": effective_params,
                    "clock_events": list(self.clock_events),
                    "log_directory": str(self.log_directory),
                }
            record, warnings = archive_livo_run(
                self.workspace, self.run_id, self.settings, self._result_target(target), prepared, manifest
            )
            self._finish_result(record)
            for warning in warnings:
                self._add_log("console", warning)
