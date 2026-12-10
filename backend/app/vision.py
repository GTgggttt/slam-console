"""TASK-005: S5 (ZED 2i + ORB-SLAM3) and S6 (ZED 2i + VINS-Fusion) live sessions."""
import fcntl
import json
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
from typing import Dict, List, Literal, Optional
from uuid import uuid4

from pydantic import BaseModel, ConfigDict, Field, StrictInt, model_validator

from .assets import OutputTarget, _allowed_target, _rename_new, _stage_file, canonical_directory
from .can_feedback import CanFeedback, check_interface, runtime_checksum_validation
from .config import OutputSettings
from .hardware import SCOUT_NODE, ControlRequest, TeleopRequest
from .nav_slam import _prepare_output_target, _write_scout_launch
from .runtime import Runtime
from .session import Cancelled, Session


# Official factory intrinsics & stereo baseline from /home/gt/下载/SN30889677.conf.
# ZED SDK outputs rectified VIEW::LEFT / VIEW::RIGHT (zero distortion, shared PinHole model).
ZED2I_SN30889677_CALIB: Dict[str, dict] = {
    "VGA": {
        "label": "VGA (672×376)",
        "width": 672,
        "height": 376,
        "fps_options": [15, 30, 60, 100],
        "default_fps": 30,
        "fx": 477.795,
        "fy": 477.9375,
        "cx": 334.0025,
        "cy": 177.55775,
        "baseline_m": 0.119809,
        "bf": round(0.119809 * 477.795, 4),
        "conf_section": "LEFT_CAM_VGA",
    },
    "HD720": {
        "label": "HD720 (1280×720)",
        "width": 1280,
        "height": 720,
        "fps_options": [15, 30, 60],
        "default_fps": 30,
        "fx": 955.59,
        "fy": 955.875,
        "cx": 637.005,
        "cy": 340.1155,
        "baseline_m": 0.119809,
        "bf": round(0.119809 * 955.59, 4),
        "conf_section": "LEFT_CAM_HD",
    },
    "HD1080": {
        "label": "HD1080 (1920×1080)",
        "width": 1920,
        "height": 1080,
        "fps_options": [15, 30],
        "default_fps": 30,
        "fx": 1911.18,
        "fy": 1911.75,
        "cx": 957.01,
        "cy": 503.231,
        "baseline_m": 0.119809,
        "bf": round(0.119809 * 1911.18, 4),
        "conf_section": "LEFT_CAM_FHD",
    },
    "HD2K": {
        "label": "HD2K (2208×1242)",
        "width": 2208,
        "height": 1242,
        "fps_options": [15],
        "default_fps": 15,
        "fx": 1911.18,
        "fy": 1911.75,
        "cx": 1101.01,
        "cy": 584.231,
        "baseline_m": 0.119809,
        "bf": round(0.119809 * 1911.18, 4),
        "conf_section": "LEFT_CAM_2K",
    },
}


def list_orbslam3_configs(workspace: Path) -> Dict[str, List[str]]:
    base = workspace / "src/orb_slam3_ros/config"
    result: Dict[str, List[str]] = {"stereo": [], "stereo_inertial": []}
    for key, folder in (("stereo", "Stereo"), ("stereo_inertial", "Stereo-Inertial")):
        directory = base / folder
        if directory.is_dir():
            result[key] = sorted(
                item.name for item in directory.glob("*.yaml")
                if item.is_file() and not item.is_symlink()
            )
    return result


def detect_zed_serial_numbers(usb_root: Path = Path("/sys/bus/usb/devices")) -> List[int]:
    """Read-only discovery of connected ZED 2i USB serial numbers (VID 2b03) via sysfs."""
    if not usb_root.is_dir():
        return []
    found = set()
    try:
        entries = list(usb_root.iterdir())
    except OSError:
        return []
    for entry in entries:
        vendor_file = entry / "idVendor"
        serial_file = entry / "serial"
        try:
            if not vendor_file.is_file() or not serial_file.is_file():
                continue
            if vendor_file.read_text(encoding="utf-8", errors="ignore").strip().lower() != "2b03":
                continue
            raw_sn = serial_file.read_text(encoding="utf-8", errors="ignore").strip()
            if raw_sn.isdigit() and len(raw_sn) >= 5:
                found.add(int(raw_sn))
        except OSError:
            continue
    return sorted(found)


class S5Settings(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    mode: Literal["stereo", "stereo_inertial"] = "stereo_inertial"
    settings_yaml: str = Field(
        "zed2i_SN30889677_HD_inertial.yaml",
        pattern=r"^[A-Za-z0-9_.-]+\.yaml$",
        max_length=96,
    )
    camera_resolution: Literal["VGA", "HD720", "HD1080", "HD2K"] = "HD720"
    camera_fps: Literal[15, 30, 60, 100] = 30
    use_official_calib: bool = True
    orb_n_features: StrictInt = Field(2800, ge=500, le=8000)
    expected_serial_number: Optional[StrictInt] = Field(None, ge=0, le=999999999)
    enable_pangolin: bool = False
    enable_record_topics: bool = True
    enable_live_preview: bool = True
    enable_live_trajectory: bool = True
    use_scout: bool = False
    confirm_drive: bool = False
    enable_motion: bool = False
    max_linear: float = Field(0.35, ge=0.05, le=0.50)
    max_angular: float = Field(0.80, ge=0.10, le=1.00)
    output: OutputSettings = Field(default_factory=OutputSettings)

    @model_validator(mode="after")
    def _validate_camera_mode(self):
        preset = ZED2I_SN30889677_CALIB[self.camera_resolution]
        if self.camera_fps not in preset["fps_options"]:
            allowed = "/".join(str(v) for v in preset["fps_options"])
            raise ValueError(f"分辨率 {self.camera_resolution} 不支持 {self.camera_fps} FPS（支持 {allowed} FPS）")
        return self


SN_IN_LOG = re.compile(r"(?:ZED opened\.\s*SN=|Serial Number\s*[:=]\s*)(\d+)")


def recent_vision_archives(workspace: Path, roots: tuple = ("data",), limit: int = 10) -> list:
    workspace = workspace.resolve()
    logs_root = workspace / "data/logs/console"
    if not logs_root.is_dir():
        return []
    records = []
    for item in sorted(logs_root.glob("s[56]_*/archive.json"), reverse=True):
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


class S6Settings(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    mode: Literal["stereo_imu", "stereo"] = "stereo_imu"
    camera_name: str = Field("zed2i", pattern=r"^[A-Za-z][A-Za-z0-9_]{0,23}$")
    serial_number: StrictInt = Field(0, ge=0, le=999999999)
    loop_closure: bool = False
    startup_timeout: StrictInt = Field(45, ge=10, le=120)
    enable_live_preview: bool = True
    enable_live_trajectory: bool = True
    output: OutputSettings = Field(default_factory=OutputSettings)


def preserve_orbslam_strays(workspace: Path, run_id: str) -> List[str]:
    pkg_dir = workspace / "src/orb_slam3_ros"
    if not pkg_dir.is_dir():
        return []
    strays = [
        pkg_dir / name for name in ("CameraTrajectory.txt", "KeyFrameTrajectory.txt")
        if (pkg_dir / name).exists() or (pkg_dir / name).is_symlink()
    ]
    moved = []
    if strays:
        backup = workspace / "data/trajectories/orbslam3" / f"{run_id}_before_start"
        backup.mkdir(parents=True, exist_ok=True)
        for item in strays:
            if item.is_symlink() or not item.is_file():
                raise ValueError(f"ORB-SLAM3 目录存在非常规残留文件：{item}")
            dest = backup / item.name
            shutil.move(str(item), str(dest))
            moved.append(str(dest))
    return moved


def resolve_orbslam3_yaml(workspace: Path, settings: S5Settings) -> Path:
    folder = "Stereo" if settings.mode == "stereo" else "Stereo-Inertial"
    allowed = list_orbslam3_configs(workspace)[settings.mode]
    if settings.settings_yaml not in allowed:
        raise ValueError(f"未找到模式 {settings.mode} 对应的标定配置：{settings.settings_yaml}")
    return (workspace / "src/orb_slam3_ros/config" / folder / settings.settings_yaml).resolve()


def _replace_yaml_scalar(text: str, key: str, value: str) -> str:
    pattern = re.compile(rf"^(\s*{re.escape(key)}\s*:\s*)([^\s#]+)(.*)$", re.MULTILINE)
    return pattern.sub(lambda m: f"{m.group(1)}{value}{m.group(3)}", text)


def write_s5_settings_yaml(base_yaml: Path, out_yaml: Path, settings: S5Settings) -> Path:
    """Write per-run OpenCV-compatible YAML preserving %YAML:1.0 and !!opencv-matrix blocks."""
    preset = ZED2I_SN30889677_CALIB[settings.camera_resolution]
    text = base_yaml.read_text(encoding="utf-8")
    fps_match = re.search(r"^\s*Camera\.fps\s*:\s*([^\s#]+)", text, re.MULTILINE)
    fps_str = (
        f"{float(settings.camera_fps):.1f}"
        if (fps_match and "." in fps_match.group(1))
        else str(int(settings.camera_fps))
    )
    updates = {
        "Camera.width": str(preset["width"]),
        "Camera.height": str(preset["height"]),
        "Camera.fps": fps_str,
        "ORBextractor.nFeatures": str(int(settings.orb_n_features)),
    }
    if settings.use_official_calib:
        updates.update({
            "Camera.fx": str(preset["fx"]),
            "Camera.fy": str(preset["fy"]),
            "Camera.cx": str(preset["cx"]),
            "Camera.cy": str(preset["cy"]),
            "Camera.bf": str(preset["bf"]),
            "Camera.k1": "0.0",
            "Camera.k2": "0.0",
            "Camera.p1": "0.0",
            "Camera.p2": "0.0",
            "Camera1.fx": str(preset["fx"]),
            "Camera1.fy": str(preset["fy"]),
            "Camera1.cx": str(preset["cx"]),
            "Camera1.cy": str(preset["cy"]),
            "Camera1.k1": "0.0",
            "Camera1.k2": "0.0",
            "Camera1.p1": "0.0",
            "Camera1.p2": "0.0",
            "Camera2.fx": str(preset["fx"]),
            "Camera2.fy": str(preset["fy"]),
            "Camera2.cx": str(preset["cx"]),
            "Camera2.cy": str(preset["cy"]),
            "Camera2.k1": "0.0",
            "Camera2.k2": "0.0",
            "Camera2.p1": "0.0",
            "Camera2.p2": "0.0",
        })
    for key, value in updates.items():
        text = _replace_yaml_scalar(text, key, value)
    out_yaml.write_text(text, encoding="utf-8")
    return out_yaml


def write_s5_launch(workspace: Path, cfg_dir: Path, traj_out: Path, csv_out: Path,
                    settings: S5Settings) -> Path:
    base_yaml = resolve_orbslam3_yaml(workspace, settings)
    yaml_path = write_s5_settings_yaml(base_yaml, cfg_dir / settings.settings_yaml, settings)
    launch_name = ("zed2i_live_stereo.launch" if settings.mode == "stereo"
                   else "zed2i_live_stereo_inertial.launch")
    template = workspace / "src/orb_slam3_ros/launch" / launch_name
    tree = ET.parse(template)
    root = tree.getroot()
    for node in list(root.findall("node")):
        if node.get("name") == "rviz":
            root.remove(node)
    arg_overrides = {
        "enable_pangolin": str(settings.enable_pangolin).lower(),
        "enable_rviz": "false",
        "output_dir": str(traj_out),
        "csv_output_dir": str(csv_out),
        "enable_record_topics": str(settings.enable_record_topics).lower(),
    }
    for arg in root.findall("arg"):
        name = arg.get("name")
        if name in arg_overrides:
            arg.set("default", arg_overrides[name])
    node_name = "zed2i_live_stereo" if settings.mode == "stereo" else "zed2i_live_stereo_inertial"
    slam_node = root.find(f"node[@name='{node_name}']")
    if slam_node is None:
        raise ValueError(f"无法定位 ORB-SLAM3 节点 {node_name}")
    slam_node.set("cwd", "ROS_HOME")

    def _upsert_param(parent, name: str, value: str, ptype: str):
        for param in parent.findall("param"):
            if param.get("name") == name:
                param.set("value", value)
                param.set("type", ptype)
                return
        ET.SubElement(parent, "param", {"name": name, "type": ptype, "value": value})

    _upsert_param(slam_node, "settings_file", str(yaml_path), "string")
    _upsert_param(slam_node, "camera_resolution", settings.camera_resolution, "string")
    _upsert_param(slam_node, "camera_fps", str(int(settings.camera_fps)), "int")
    out_launch = cfg_dir / "s5_orbslam3.launch"
    tree.write(out_launch, encoding="utf-8", xml_declaration=True)
    return out_launch


def _count_pose_rows(path: Path) -> int:
    with path.open("r", encoding="utf-8", errors="replace") as stream:
        return sum(1 for line in stream if line.strip() and not line.lstrip().startswith("#"))


def publish_vision_archive(scenario: str, run_id: str, map_name: Optional[str],
                           target: OutputTarget, staged_sources: List[tuple],
                           manifest_base: dict) -> dict:
    final_name = f"{map_name}-{run_id}" if map_name else run_id
    stage_name = f".{run_id}.partial"
    descriptor = target.open()
    stage = Path("/proc/self/fd") / str(descriptor) / stage_name
    created = False
    published = False
    try:
        os.mkdir(stage_name, dir_fd=descriptor)
        created = True
        artifacts = []
        primary_traj = None
        for src_path, kind in staged_sources:
            if not src_path.is_file() or src_path.is_symlink():
                continue
            item = _stage_file(src_path, stage / src_path.name)
            entry = dict(item, kind=kind)
            if kind == "trajectory":
                entry["poses"] = _count_pose_rows(stage / src_path.name)
                if entry["poses"] > 0 and primary_traj is None:
                    primary_traj = src_path.name
            artifacts.append(entry)

        final_dir = target.directory / final_name
        status = "saved" if primary_traj is not None else "diagnostics_only"
        record = {
            "scenario": scenario,
            "run_id": run_id,
            "name": map_name or run_id,
            "status": status,
            "map_path": str(final_dir / primary_traj) if primary_traj else None,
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


class VisionRuntime(Runtime):
    def __init__(self, workspace: Path):
        super().__init__(workspace, 0)
        self.drive_window = os.environ.get("CONSOLE_SCOUT_STATIC_WINDOW") == "1"
        self.motion_window = self.drive_window and os.environ.get("CONSOLE_SCOUT_MOTION_WINDOW") == "1"

    def environment(self, settings):
        env = dict(os.environ, ROS_MASTER_URI=self.master_uri, PYTHONUNBUFFERED="1")
        env.pop("CONSOLE_PIN", None)
        return env

    def open_feedback(self):
        check_interface()
        return CanFeedback()

    def spawn(self, command, settings, log_directory, cwd=None, ros_home=None):
        if cwd is None and ros_home is None:
            return super().spawn(command, settings, log_directory)
        env = self.environment(settings)
        env["ROS_LOG_DIR"] = str(log_directory / "ros")
        log_root = log_directory.resolve()
        for label, path in (("cwd", cwd), ("ros_home", ros_home)):
            if path is None:
                continue
            candidate = Path(path)
            if candidate.is_symlink() or not candidate.is_dir():
                raise ValueError(f"S5 {label} 不是有效目录：{candidate}")
            resolved = candidate.resolve()
            if resolved != log_root and log_root not in resolved.parents:
                raise ValueError(f"S5 {label} 必须位于本轮会话目录内：{candidate}")
        if ros_home is not None:
            env["ROS_HOME"] = str(Path(ros_home).resolve())
        work_dir = Path(cwd).resolve() if cwd is not None else self.workspace
        return subprocess.Popen(
            command,
            cwd=work_dir,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            encoding="utf-8",
            errors="replace",
            start_new_session=True,
        )

    def check_zed_hardware(self, need_display: bool = False):
        if need_display and not os.environ.get("DISPLAY"):
            raise RuntimeError("启用 Pangolin 窗口需要车端桌面会话提供 DISPLAY")
        if not Path("/usr/local/zed").is_dir():
            raise RuntimeError("未检测到 ZED SDK (/usr/local/zed)")
        usb_root = Path("/sys/bus/usb/devices")
        vendors = [
            p.read_text(encoding="utf-8", errors="ignore").strip().lower()
            for p in usb_root.glob("*/idVendor") if p.is_file()
        ]
        if "2b03" not in vendors:
            raise RuntimeError("未检测到 ZED 2i USB 设备（VID 2b03），请检查 USB 3.0 连接")

    def preflight_s5(self, settings: S5Settings):
        try:
            if self.master_online():
                raise RuntimeError("检测到外部 ROS Master，请先在冲突面板确认身份或停止外部会话")
            resolve_orbslam3_yaml(self.workspace, settings)
            self.check_zed_hardware(need_display=settings.enable_pangolin)
            scout_note = ""
            if settings.use_scout:
                verified, reason = runtime_checksum_validation(self.workspace)
                if not verified:
                    raise RuntimeError("S5 Scout 启动受阻：" + reason)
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
                scout_note = f"，Scout CAN {protocol}"
            detected = detect_zed_serial_numbers()
            if settings.expected_serial_number is None or settings.expected_serial_number == 0:
                sn_label = (f"SN 自动检测（当前连接 {detected[0]}）"
                            if len(detected) == 1 else "SN 自动检测")
            else:
                sn_label = f"核对 SN {settings.expected_serial_number}"
            calib_note = "SN30889677 官方标定" if settings.use_official_calib else settings.settings_yaml
            return True, (
                f"S5 预检通过（模式 {settings.mode}，{settings.camera_resolution}@{settings.camera_fps}fps，"
                f"ORB特征点 {settings.orb_n_features}，标定 {calib_note}，{sn_label}{scout_note}）"
            )
        except (RuntimeError, OSError, ValueError) as error:
            return False, str(error)

    def s5_rviz_command(self, settings: S5Settings) -> List[str]:
        cfg = self.workspace / "src/orb_slam3_ros/config/orb_slam3_no_imu.rviz"
        cmd = ["rviz", "-d", str(cfg)] if cfg.is_file() else ["rviz"]
        cmd.append("__name:=s5_console_rviz")
        node = "/zed2i_live_stereo" if settings.mode == "stereo" else "/zed2i_live_stereo_inertial"
        # The shared RViz preset targets the older bag-playback topic names.
        # Remap only this viewer; keep the live publishers and vendor preset intact.
        cmd.append("/cam0/image_raw:=/camera/left/image_rect")
        for topic in ("tracking_image", "tracked_points", "all_points", "kf_markers"):
            cmd.append(f"/orb_slam3/{topic}:={node}/{topic}")
        return cmd

    def preflight_s6(self, settings: S6Settings):
        try:
            if self.master_online():
                raise RuntimeError("检测到外部 ROS Master，请先在冲突面板确认身份或停止外部会话")
            config_dir = self.workspace / "src/VINS-Fusion/config/zed2i_live"
            runner = config_dir / "run_live.py"
            if not runner.is_file():
                raise RuntimeError("未找到 VINS-Fusion 实时运行入口 run_live.py")
            cfg_name = ("zed2i_live_stereo_config.yaml" if settings.mode == "stereo"
                        else "zed2i_live_stereo_imu_config.yaml")
            if not (config_dir / cfg_name).is_file():
                raise RuntimeError(f"未找到 VINS-Fusion 配置文件 {cfg_name}")
            self.check_zed_hardware(need_display=False)
            detected = detect_zed_serial_numbers()
            if settings.serial_number == 0:
                sn_label = (f"SN 自动检测（当前连接 {detected[0]}）"
                            if len(detected) == 1 else "SN 自动检测")
            else:
                sn_label = f"SN {settings.serial_number}"
            mode_label = "Stereo 纯双目" if settings.mode == "stereo" else "Stereo-IMU"
            return True, f"S6 预检通过（{mode_label}，相机 {settings.camera_name}，{sn_label}）"
        except (RuntimeError, OSError, ValueError) as error:
            return False, str(error)

    def s6_command(self, settings: S6Settings, vins_out: Path) -> List[str]:
        runner = self.workspace / "src/VINS-Fusion/config/zed2i_live/run_live.py"
        cmd = [
            sys.executable, str(runner),
            "--mode", settings.mode,
            "--camera-name", settings.camera_name,
            "--serial-number", str(settings.serial_number),
            "--timeout", str(settings.startup_timeout),
            "--output-root", str(vins_out),
        ]
        if settings.loop_closure:
            cmd.append("--loop")
        return cmd


class VisionSession(Session):
    def __init__(self, runtime: VisionRuntime, profiles: dict):
        self.profiles = profiles
        super().__init__(runtime, SimpleNamespace(settings=S5Settings(), startup_timeout=40))
        self.active_scenario: Literal["s5", "s6"] = "s5"
        self.s5_settings = S5Settings()
        self.s6_settings = S6Settings()
        self.detected_serial_number: Optional[int] = None
        self.sn_warning: Optional[str] = None
        self.safety = {}
        self.safety_at = 0.0
        self.can_protocol = None
        self.ipc_dir: Optional[Path] = None
        self.unhealthy_since: Dict[str, float] = {}
        self.preview_path: Optional[Path] = None

    def topic_names(self):
        if self.active_scenario == "s5":
            node = "/zed2i_live_stereo" if self.s5_settings.mode == "stereo" else "/zed2i_live_stereo_inertial"
            base = [f"{node}/camera_pose", f"{node}/slam_odometry"]
            if self.s5_settings.mode == "stereo_inertial" and self.s5_settings.enable_record_topics:
                base = ["/camera/left/image_rect", "/camera/imu", *base]
            if self.s5_settings.use_scout:
                base = ["/odom", *base]
            return tuple(base)
        cam = f"/{self.s6_settings.camera_name}/zed_node"
        if self.s6_settings.mode == "stereo":
            return (
                f"{cam}/left/image_rect_color",
                "/vins_estimator/odometry",
                "/vins_estimator/image_track",
            )
        return (
            f"{cam}/left/image_rect_color",
            f"{cam}/imu/data",
            "/vins_estimator/odometry",
            "/vins_estimator/imu_propagate",
            "/vins_estimator/image_track",
        )

    def preview_image_path(self) -> Optional[Path]:
        with self.lock:
            if self.active_scenario not in ("s5", "s6") or self.preview_path is None or self.log_directory is None:
                return None
            candidate = self.preview_path
            log_root = self.log_directory.resolve()
        try:
            if candidate.is_symlink() or not candidate.is_file():
                return None
            resolved = candidate.resolve()
            if log_root not in resolved.parents:
                return None
            return resolved
        except OSError:
            return None

    def snapshot(self):
        with self.lock:
            live = time.monotonic() - self.report_at < 1.5
            topics = self.report.get("topics", {}) if live else {}
            settings_dump = (self.s5_settings.model_dump() if self.active_scenario == "s5"
                             else self.s6_settings.model_dump())
            safety_snap = self.safety.copy() if time.monotonic() - self.safety_at < 0.6 else {}
            live_preview_enabled = (
                self.s5_settings.enable_live_preview
                if self.active_scenario == "s5" else self.s6_settings.enable_live_preview
            )
            has_preview = bool(
                live_preview_enabled
                and self.preview_path is not None
                and self.preview_path.is_file()
                and not self.preview_path.is_symlink()
            )
            track_traj = (
                self.s5_settings.enable_live_trajectory
                if self.active_scenario == "s5" else self.s6_settings.enable_live_trajectory
            )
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
                "pose": self.report.get("pose") if (live and track_traj) else None,
                "trajectory": (self.report.get("trajectory") if (live and track_traj)
                               else {"points": [], "distance_m": 0.0, "count": 0}),
                "preview_seq": int(self.report.get("preview_seq", 0)) if (live and has_preview) else 0,
                "has_preview": has_preview,
                "rviz": "rviz" in self.children and self.children["rviz"].poll() is None,
                "detected_serial_number": self.detected_serial_number,
                "sn_warning": self.sn_warning,
                "can_protocol": self.can_protocol,
                "safety": safety_snap,
                "drive_window": self.runtime.drive_window,
                "motion_window": self.runtime.motion_window,
                "motion_allowed": bool(safety_snap.get("motion_allowed")),
                "use_scout": bool(self.active_scenario == "s5" and self.s5_settings.use_scout),
                "logs": list(self.logs),
                "settings": settings_dump,
                "log_directory": str(self.log_directory or ""),
            }

    def preflight_s5(self, settings: S5Settings):
        with self.lock:
            if self.worker is not None:
                return False, f"已有 {self.active_scenario.upper()} 会话正在运行"
        cfg = self.profiles["s5"]
        try:
            _prepare_output_target(self.workspace, settings.output, cfg["default_output_dir"],
                                   tuple(cfg["allowed_output_roots"]), cfg["minimum_free_bytes"])
        except (OSError, ValueError) as error:
            return False, str(error)
        return self.runtime.preflight_s5(settings)

    def preflight_s6(self, settings: S6Settings):
        with self.lock:
            if self.worker is not None:
                return False, f"已有 {self.active_scenario.upper()} 会话正在运行"
        cfg = self.profiles["s6"]
        try:
            _prepare_output_target(self.workspace, settings.output, cfg["default_output_dir"],
                                   tuple(cfg["allowed_output_roots"]), cfg["minimum_free_bytes"])
        except (OSError, ValueError) as error:
            return False, str(error)
        return self.runtime.preflight_s6(settings)

    def start_s5(self, settings: S5Settings):
        if settings.use_scout and (not self.runtime.drive_window or not settings.confirm_drive):
            raise RuntimeError("S5 启用 Scout 底盘需要车端窗口授权和界面确认")
        if settings.enable_motion and (
                not settings.use_scout or not self.runtime.motion_window or not settings.confirm_drive):
            raise RuntimeError("S5 解锁底盘人工移动需要启用底盘、车端 CONSOLE_SCOUT_MOTION_WINDOW=1 及界面安全确认")
        with self.lock:
            if self.worker is not None:
                raise RuntimeError(f"已有 {self.active_scenario.upper()} 会话")
            self.active_scenario = "s5"
            self.s5_settings = settings
            self._init_run("s5", self.profiles["s5"]["startup_timeout"])
            self.worker = threading.Thread(target=self._run_s5, daemon=True, name="s5-session")
            self.worker.start()
            return self.snapshot()

    def start_s6(self, settings: S6Settings):
        with self.lock:
            if self.worker is not None:
                raise RuntimeError(f"已有 {self.active_scenario.upper()} 会话")
            self.active_scenario = "s6"
            self.s6_settings = settings
            self._init_run("s6", max(self.profiles["s6"]["startup_timeout"], settings.startup_timeout + 15))
            if settings.serial_number == 0:
                detected = detect_zed_serial_numbers()
                if len(detected) == 1:
                    self.detected_serial_number = detected[0]
            self.worker = threading.Thread(target=self._run_s6, daemon=True, name="s6-session")
            self.worker.start()
            return self.snapshot()

    def _init_run(self, scenario: str, timeout: int):
        self.cancel.clear()
        self.logs.clear()
        self.report = {}
        self.report_at = 0.0
        self.safety = {}
        self.safety_at = 0.0
        self.can_protocol = None
        self.ipc_dir = None
        self.unhealthy_since.clear()
        self.preview_path = None
        self.error = self.map_path = self.manifest_path = None
        self.detected_serial_number = None
        self.sn_warning = None
        self.save_status = "pending"
        self.run_id = f"{scenario}_{datetime.now().strftime('%Y%m%d_%H%M%S')}_{uuid4().hex[:8]}"
        self.log_directory = self.workspace / "data/logs/console" / self.run_id
        self.profile.startup_timeout = timeout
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
        match = SN_IN_LOG.search(line)
        if match:
            actual_sn = int(match.group(1))
            with self.lock:
                self.detected_serial_number = actual_sn
                expected = (self.s5_settings.expected_serial_number
                            if self.active_scenario == "s5" else self.s6_settings.serial_number)
                if expected is not None and expected > 0 and actual_sn != expected:
                    self.sn_warning = (
                        f"打开的相机序列号 SN={actual_sn} 与当前标定/配置期望 SN={expected} 不一致，请核对标定文件"
                    )
            self.changed.set()
        super()._add_log(name, line)

    def _ipc(self, action: str, **params):
        if self.ipc_dir is None:
            raise RuntimeError("当前会话未启用车端速度仲裁器")
        remote = str(self.ipc_dir / "guard")
        address = "\0vision-" + uuid4().hex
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

    def _safety_ready(self, connected: bool = False) -> bool:
        state = self.snapshot()["safety"]
        return bool(state.get("ready")) and (not connected or bool(state.get("driver_connected")))

    def teleop(self, request: TeleopRequest):
        with self.lock:
            if request.run_id != self.run_id or self.ipc_dir is None or self.phase != "RUNNING":
                raise RuntimeError("底盘遥控会话不可用，请先等待启用底盘的 S5 会话运行就绪")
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

    def control(self, request: ControlRequest):
        with self.lock:
            if request.run_id != self.run_id or self.ipc_dir is None:
                raise RuntimeError("安全控制会话不匹配或不可用")
            if request.action == "reset" and self.phase != "RUNNING":
                raise RuntimeError("仅运行就绪状态下允许复位急停")
            result = self._ipc(request.action)
            self._add_log("safety", "软件急停已锁存" if request.action == "estop" else "软件急停已复位")
            return result

    def global_estop(self):
        with self.lock:
            if self.worker is None or self.ipc_dir is None:
                return False
            try:
                self._ipc("estop")
                self._add_log("safety", "全局急停已触发（零速锁存）")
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
                if self.active_scenario == "s5":
                    cmd = self.runtime.s5_rviz_command(self.s5_settings)
                    if self.s5_settings.mode == "stereo" or not self.s5_settings.enable_record_topics:
                        self._add_log("console", "当前模式未发布原始左图；RViz 请查看 tracking img，原始左图需 Stereo-Inertial 并开启录包话题")
                else:
                    cmd = ["roslaunch", "vins", "vins_rviz.launch"]
                self._start_rviz(cmd)
            return self.snapshot()

    def _topics_ready(self, required, need_tf=False):
        snap = self.snapshot()
        return all(snap["topics"].get(t, {}).get("ready") for t in required) and (not need_tf or snap["tf"])

    def _acquire_lock(self) -> int:
        lock_path = self.workspace / "data/logs/fastlio2/start.lock"
        lock_path.parent.mkdir(parents=True, exist_ok=True)
        fd = os.open(str(lock_path), os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o664)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return fd
        except BlockingIOError as conflict:
            os.close(fd)
            raise RuntimeError("已有会话持有工作区共享资源锁") from conflict

    def _run_s5(self):
        lock_fd = None
        ipc = None
        error = None
        ready = False
        traj_out = self.log_directory / "traj_out"
        csv_out = self.log_directory / "csv_out"
        work_dir = self.log_directory / "orbslam3_cwd"
        try:
            self.log_directory.mkdir(parents=True)
            traj_out.mkdir()
            csv_out.mkdir()
            work_dir.mkdir()
            with self.lock:
                self.preview_path = (
                    self.log_directory / "tracking_preview.jpg"
                    if self.s5_settings.enable_live_preview else None
                )
            lock_fd = self._acquire_lock()
            cfg = self.profiles["s5"]
            target = _prepare_output_target(self.workspace, self.s5_settings.output, cfg["default_output_dir"],
                                            tuple(cfg["allowed_output_roots"]), cfg["minimum_free_bytes"])
            ok, detail = self.runtime.preflight_s5(self.s5_settings)
            self._add_log("preflight", detail)
            if not ok:
                raise RuntimeError(detail)
            strays = preserve_orbslam_strays(self.workspace, self.run_id)
            if strays:
                self._add_log("console", f"已隔离 ORB-SLAM3 历史残留轨迹 {len(strays)} 个文件")
            cfg_dir = self.log_directory / "cfg"
            cfg_dir.mkdir()
            launch_path = write_s5_launch(self.workspace, cfg_dir, traj_out, csv_out, self.s5_settings)
            vel_topic = ""
            if self.s5_settings.use_scout:
                ipc = tempfile.TemporaryDirectory(prefix="console-s5-drive-")
                self.ipc_dir = Path(ipc.name)
                vel_topic = f"/console_drive/run_{uuid4().hex}/final_velocity"
                _write_scout_launch(cfg_dir / "scout.launch", vel_topic, pub_tf=True)
            self.started_at = datetime.now().astimezone().isoformat()

            self._stage("master", self.runtime.master_command())
            self._wait_for(self.runtime.master_online, "ROS Master")
            node = "/zed2i_live_stereo" if self.s5_settings.mode == "stereo" else "/zed2i_live_stereo_inertial"
            probe_cmd = [
                sys.executable, str(Path(__file__).with_name("vision_probe.py")),
                "world", "camera", *self.topic_names(),
            ]
            if self.s5_settings.enable_live_preview and self.preview_path is not None:
                probe_cmd.extend(["--preview-topic", f"{node}/tracking_image", "--preview-out", str(self.preview_path)])
            if not self.s5_settings.enable_live_trajectory:
                probe_cmd.append("--no-trajectory")
            self._stage("probe", probe_cmd)
            if self.s5_settings.use_scout:
                manual_gate = "1" if (self.s5_settings.enable_motion and self.runtime.motion_window) else "0"
                self._stage("safety", [
                    sys.executable, str(Path(__file__).with_name("drive_worker.py")),
                    str(self.ipc_dir / "guard"), vel_topic, SCOUT_NODE, str(os.getpid()),
                    "", "0", str(self.s5_settings.max_linear), str(self.s5_settings.max_angular), manual_gate,
                ])
                self._wait_for(lambda: self._safety_ready(), "车端安全出口和 CAN 反馈")
                self._stage("scout", ["roslaunch", "--required", str(cfg_dir / "scout.launch")])
                self._wait_for(lambda: self._safety_ready(True) and self._topics_ready(("/odom",)), "Scout 底盘轮速")
            self._stage(
                "orbslam3",
                ["roslaunch", "--required", "--sigint-timeout=25", str(launch_path)],
                cwd=work_dir,
                ros_home=work_dir,
            )
            self._wait_for(lambda: self._topics_ready((f"{node}/slam_odometry",)), "ORB-SLAM3 实时里程计")
            with self.lock:
                self.phase, self.step = "RUNNING", "orbslam3"
            ready = True
            while not self.cancel.wait(0.2):
                self._check_children()
                if self.s5_settings.use_scout:
                    if self._safety_ready(True):
                        self.unhealthy_since.pop("safety", None)
                    else:
                        first_bad = self.unhealthy_since.setdefault("safety", time.monotonic())
                        if time.monotonic() - first_bad >= 0.6:
                            raise RuntimeError("底盘安全出口或 CAN 反馈丢失")
        except Cancelled:
            pass
        except Exception as failure:
            error = str(failure) or type(failure).__name__
        finally:
            if self.ipc_dir is not None:
                try:
                    self._ipc("estop")
                except RuntimeError:
                    pass
            stop_error = self._stop_children(("rviz", "scout", "orbslam3", "safety", "probe", "master"),
                                             long_stop="orbslam3")
            with self.lock:
                self.ipc_dir = None
            if ipc is not None:
                ipc.cleanup()
            if stop_error:
                error = f"{error}；{stop_error}" if error else stop_error
            if ready and error is None:
                try:
                    sources = [
                        (traj_out / "CameraTrajectory.txt", "trajectory"),
                        (traj_out / "KeyFrameTrajectory.txt", "trajectory"),
                        *((item, "odometry_csv") for item in sorted(csv_out.glob("*.csv"))),
                    ]
                    manifest = {
                        "started_at": getattr(self, "started_at", None),
                        "stopped_at": datetime.now().astimezone().isoformat(),
                        "settings": self.s5_settings.model_dump(),
                        "detected_serial_number": self.detected_serial_number,
                        "sn_warning": self.sn_warning,
                        "log_directory": str(self.log_directory),
                    }
                    record = publish_vision_archive("s5", self.run_id, self.s5_settings.output.map_name,
                                                    self._result_target(target), sources, manifest)
                    self._finish_result(record, [source for source, _ in sources])
                except Exception as arch_error:
                    error = str(arch_error)
            self._finalize(lock_fd, error)

    def _run_s6(self):
        lock_fd = None
        error = None
        ready = False
        vins_out = self.log_directory / "vins_out"
        try:
            self.log_directory.mkdir(parents=True)
            vins_out.mkdir()
            with self.lock:
                self.preview_path = (
                    self.log_directory / "vins_preview.jpg"
                    if self.s6_settings.enable_live_preview else None
                )
            lock_fd = self._acquire_lock()
            cfg = self.profiles["s6"]
            target = _prepare_output_target(self.workspace, self.s6_settings.output, cfg["default_output_dir"],
                                            tuple(cfg["allowed_output_roots"]), cfg["minimum_free_bytes"])
            ok, detail = self.runtime.preflight_s6(self.s6_settings)
            self._add_log("preflight", detail)
            if not ok:
                raise RuntimeError(detail)
            self.started_at = datetime.now().astimezone().isoformat()
            # run_live.py starts zed2i_vins_camera.launch, runs stereo (+ optional stationary IMU)
            # startup checks, then launches vins_node.
            self._stage("master", self.runtime.master_command())
            self._wait_for(self.runtime.master_online, "ROS Master")
            probe_cmd = [
                sys.executable, str(Path(__file__).with_name("vision_probe.py")),
                "-", "-", *self.topic_names(),
            ]
            if self.s6_settings.enable_live_preview and self.preview_path is not None:
                probe_cmd.extend([
                    "--preview-topic", "/vins_estimator/image_track",
                    "--preview-fallback-topic", f"/{self.s6_settings.camera_name}/zed_node/left/image_rect_color",
                    "--preview-out", str(self.preview_path),
                ])
            if not self.s6_settings.enable_live_trajectory:
                probe_cmd.append("--no-trajectory")
            self._stage("probe", probe_cmd)
            self._stage("vins", self.runtime.s6_command(self.s6_settings, vins_out))
            ready_topic = ("/vins_estimator/odometry" if self.s6_settings.mode == "stereo"
                           else "/vins_estimator/imu_propagate")
            stage_label = ("ZED 双目自检与 VINS-Fusion 纯双目启动" if self.s6_settings.mode == "stereo"
                           else "ZED 静止标定自检与 VINS-Fusion 启动")
            self._wait_for(
                lambda: self._topics_ready((ready_topic,))
                or any("[running]" in item["line"] for item in self.logs),
                stage_label,
            )
            with self.lock:
                self.phase, self.step = "RUNNING", "vins"
            ready = True
            while not self.cancel.wait(0.2):
                self._check_children()
        except Cancelled:
            pass
        except Exception as failure:
            error = str(failure) or type(failure).__name__
        finally:
            stop_error = self._stop_children(("rviz", "vins", "probe", "master"),
                                             long_stop="vins", group_stop_vins=True)
            if stop_error:
                error = f"{error}；{stop_error}" if error else stop_error
            if ready and error is None:
                try:
                    subdirs = sorted(p for p in vins_out.iterdir() if p.is_dir())
                    latest = subdirs[-1] if subdirs else vins_out
                    sources = [
                        (latest / "vio.csv", "trajectory"),
                        (latest / "vio_loop.csv", "trajectory"),
                        (latest / "calibration_check.json", "calibration"),
                        (latest / "startup_check.json", "diagnostics"),
                        (latest / "runtime_summary.json", "summary"),
                    ]
                    manifest = {
                        "started_at": getattr(self, "started_at", None),
                        "stopped_at": datetime.now().astimezone().isoformat(),
                        "settings": self.s6_settings.model_dump(),
                        "log_directory": str(self.log_directory),
                    }
                    record = publish_vision_archive("s6", self.run_id, self.s6_settings.output.map_name,
                                                    self._result_target(target), sources, manifest)
                    self._finish_result(record, [source for source, kind in sources if kind == "trajectory"])
                except Exception as arch_error:
                    error = str(arch_error)
            self._finalize(lock_fd, error)

    def _spawn(self, name, command, cwd=None, ros_home=None):
        if cwd is None and ros_home is None:
            return super()._spawn(name, command)
        child = self.runtime.spawn(command, self.settings, self.log_directory, cwd=cwd, ros_home=ros_home)
        with self.lock:
            self.children[name] = child
        threading.Thread(target=self._read, args=(name, child, self.log_directory), daemon=True).start()
        self._add_log("console", "已启动 {}，PID {}".format(name, child.pid))
        return child

    def _stage(self, name: str, command: list, cwd: Optional[Path] = None, ros_home: Optional[Path] = None):
        self._check_children()
        with self.lock:
            self.phase, self.step = "STARTING", name
        self._spawn(name, command, cwd=cwd, ros_home=ros_home)

    def _stop_children(self, order: tuple, long_stop: str = "", group_stop_vins: bool = False) -> Optional[str]:
        with self.lock:
            self.phase, self.step = "STOPPING_SAVING", "stopping"
        failures = []
        for name in order:
            child = self.children.get(name)
            if child is None:
                continue
            timeout = 25 if name == long_stop else 8
            is_launch = name in {"master", "orbslam3", "scout"} and not (name == "vins" and group_stop_vins)
            try:
                if not self._terminate(child, timeout, is_launch):
                    failures.append(name)
            except OSError as failure:
                failures.append(f"{name} ({failure})")
        return ("进程未确认退出：" + ", ".join(failures)) if failures else None

    def _finalize(self, lock_fd, error: Optional[str]):
        if lock_fd is not None:
            os.close(lock_fd)
        with self.lock:
            self.children.clear()
            self.phase, self.step = ("ERROR" if error else "IDLE"), None
            self.error = error
            if error:
                self.save_status = "failed"
            elif self.save_status == "pending":
                self.save_status = "cancelled"
            self.report_at = 0.0
            self.safety = {}
            self.safety_at = 0.0
            self.unhealthy_since.clear()
            self.worker = None
            if error:
                self._add_log("console", error)
