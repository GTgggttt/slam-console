"""TASK-005: Cross-scenario universal Rosbag recorder with low-disk auto-seal."""
import json
import os
import re
import shutil
import signal
import subprocess
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Literal, Optional
from uuid import uuid4

import yaml
from pydantic import BaseModel, ConfigDict, Field, field_validator

from .assets import OutputTarget
from .config import OutputSettings
from .nav_slam import _prepare_output_target
from .results import fingerprint, write_json
from .runtime import Runtime


PRESET_TOPICS: Dict[str, List[str]] = {
    "s0": ["/odom", "/imu/data", "/rslidar_points", "/tf", "/tf_static"],
    "s1": ["/odom", "/imu/data", "/odometry/filtered", "/tf", "/tf_static"],
    "s2": ["/rslidar_points", "/odom", "/map", "/tf", "/tf_static"],
    "s3": ["/rslidar_points", "/imu/data", "/points_fastlio", "/Odometry", "/cloud_registered", "/tf", "/tf_static"],
    "s4": ["/odom", "/rslidar_points", "/scan", "/amcl_pose", "/tf", "/tf_static"],
    "s5": ["/camera/left/image_rect", "/camera/right/image_rect", "/camera/imu",
           "/zed2i_live_stereo_inertial/slam_odometry", "/tf", "/tf_static"],
    "s6": ["/zed2i/zed_node/left/image_rect_color", "/zed2i/zed_node/right/image_rect_color",
           "/zed2i/zed_node/imu/data", "/vins_estimator/odometry", "/tf", "/tf_static"],
    "s7": ["/rslidar_points", "/imu/data", "/fast_livo2/odometry", "/fast_livo2/cloud_registered", "/tf", "/tf_static"],
}

TOPIC_PATTERN = re.compile(r"^/[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*$")


class BagStartRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    scenario: Literal["s0", "s1", "s2", "s3", "s4", "s5", "s6", "s7"] = "s3"
    topics: List[str] = Field(default_factory=list, max_length=32)
    output_dir: Optional[str] = Field(None, max_length=300)
    bag_name: Optional[str] = Field(None, max_length=48)
    defer_save: bool = True

    @field_validator("topics")
    @classmethod
    def check_topics(cls, values: List[str]) -> List[str]:
        cleaned = []
        for raw in values:
            topic = raw.strip()
            if not topic:
                continue
            if len(topic) > 128 or not TOPIC_PATTERN.fullmatch(topic):
                raise ValueError(f"非法 ROS 话题名称：{topic}")
            if topic not in cleaned:
                cleaned.append(topic)
        return cleaned

    @field_validator("bag_name")
    @classmethod
    def check_bag_name(cls, value: Optional[str]) -> Optional[str]:
        if value is None or not value.strip():
            return None
        cleaned = value.strip()
        if not re.fullmatch(r"[A-Za-z0-9_-]{1,48}", cleaned):
            raise ValueError("包名前缀仅允许字母、数字、下划线和短横线")
        return cleaned


class BagRuntime:
    def __init__(self, workspace: Path, runtime: Optional[Runtime] = None):
        self.workspace = workspace
        self.base_runtime = runtime or Runtime(workspace, 0)
        self.min_start_free_bytes = 2 * 1024 ** 3
        self.warn_free_bytes = int(1.5 * 1024 ** 3)
        self.auto_stop_free_bytes = 1 * 1024 ** 3

    def master_online(self) -> bool:
        return self.base_runtime.master_online()

    def free_bytes(self, directory: Path) -> int:
        anchor = next(item for item in (directory, *directory.parents) if item.exists())
        return shutil.disk_usage(anchor).free

    def spawn_bag(self, bag_path: Path, topics: List[str], log_file: Path):
        env = dict(os.environ, ROS_MASTER_URI=self.base_runtime.master_uri, PYTHONUNBUFFERED="1")
        env.pop("CONSOLE_PIN", None)
        cmd = ["rosbag", "record", "-O", str(bag_path), *topics]
        stream = log_file.open("a", encoding="utf-8")
        try:
            return subprocess.Popen(
                cmd, cwd=self.workspace, env=env,
                stdout=stream, stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        finally:
            stream.close()

    def inspect_bag(self, bag_path: Path) -> Optional[dict]:
        if not bag_path.is_file() or bag_path.is_symlink() or bag_path.stat().st_size == 0:
            return None
        try:
            env = dict(os.environ, ROS_MASTER_URI=self.base_runtime.master_uri)
            env.pop("CONSOLE_PIN", None)
            res = subprocess.run(
                ["rosbag", "info", "-y", str(bag_path)],
                cwd=self.workspace, env=env, capture_output=True, text=True, timeout=8,
            )
            if res.returncode == 0 and res.stdout.strip():
                info = yaml.safe_load(res.stdout)
                if isinstance(info, dict):
                    return {
                        "duration": info.get("duration"),
                        "messages": info.get("messages"),
                        "size": info.get("size", bag_path.stat().st_size),
                    }
        except (OSError, subprocess.SubprocessError, yaml.YAMLError):
            pass
        return {"duration": None, "messages": None, "size": bag_path.stat().st_size}


class BagRecorder:
    def __init__(self, runtime: BagRuntime, allowed_roots: tuple = ("data",)):
        self.runtime = runtime
        self.workspace = runtime.workspace
        self.allowed_roots = allowed_roots
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.worker: Optional[threading.Thread] = None
        self.child: Optional[subprocess.Popen] = None
        self.phase: Literal["IDLE", "RECORDING", "STOPPING", "ERROR"] = "IDLE"
        self.run_id: Optional[str] = None
        self.bag_id: Optional[str] = None
        self.bag_path: Optional[str] = None
        self.manifest_path: Optional[str] = None
        self.save_status: str = "idle"
        self.results = None
        self.topics: List[str] = []
        self.size_bytes: int = 0
        self.free_bytes: Optional[int] = None
        self.started_mono: float = 0.0
        self.duration_s: float = 0.0
        self.low_space_warning: bool = False
        self.warning_detail: Optional[str] = None
        self.error: Optional[str] = None
        self.recent = deque(maxlen=10)

    def presets(self) -> Dict[str, List[str]]:
        return {k: list(v) for k, v in PRESET_TOPICS.items()}

    def snapshot(self) -> dict:
        with self.lock:
            duration = (round(time.monotonic() - self.started_mono, 1)
                        if self.phase == "RECORDING" and self.started_mono else round(self.duration_s, 1))
            return {
                "phase": self.phase,
                "run_id": self.run_id,
                "bag_id": self.bag_id,
                "bag_path": self.bag_path,
                "manifest_path": self.manifest_path,
                "save_status": self.save_status,
                "topics": list(self.topics),
                "size_bytes": self.size_bytes,
                "free_bytes": self.free_bytes,
                "duration_s": duration,
                "low_space_warning": self.low_space_warning,
                "warning_detail": self.warning_detail,
                "error": self.error,
                "recent": list(self.recent),
            }

    def on_decision(self, run_id: str, action: str, result: dict):
        with self.lock:
            if action == "save":
                record = result.get("record") or {}
                saved_bag = record.get("bag_path") or record.get("map_path")
                saved_manifest = record.get("manifest_path")
                if saved_bag and not any(item.get("bag_id") == run_id for item in self.recent):
                    self.recent.appendleft({
                        "bag_id": run_id,
                        "scenario": str(record.get("scenario") or result.get("scenario") or "bag"),
                        "bag_path": str(saved_bag),
                        "manifest_path": str(saved_manifest or ""),
                        "size_bytes": int(record.get("size_bytes") or sum(f.get("bytes", 0) for f in result.get("files", []))),
                        "duration_s": float(record.get("duration_s") or 0.0),
                    })
                if self.run_id == run_id and self.worker is None:
                    self.save_status = "saved"
                    self.bag_path = saved_bag
                    self.manifest_path = saved_manifest
            elif action == "discard":
                if self.run_id == run_id and self.worker is None:
                    self.save_status = "discarded"
                    self.bag_path = None
                    self.manifest_path = None

    def start(self, request: BagStartRequest) -> dict:
        topics = request.topics or PRESET_TOPICS[request.scenario]
        out_settings = OutputSettings(output_dir=request.output_dir, map_name=request.bag_name)
        target = _prepare_output_target(
            self.workspace, out_settings, "data/bags",
            self.allowed_roots, self.runtime.min_start_free_bytes,
        )
        if not self.runtime.master_online():
            raise RuntimeError("当前无在线 ROS Master，请先启动任一场景后再开启录包")
        with self.lock:
            if self.worker is not None:
                raise RuntimeError("已有 Rosbag 录制任务正在运行")
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            prefix = f"{request.bag_name}_{stamp}" if request.bag_name else f"{request.scenario}_{stamp}"
            use_staging = bool(request.defer_save and self.results is not None)
            run_id = f"bag_{prefix}_{uuid4().hex[:6]}" if use_staging else f"{prefix}_{uuid4().hex[:6]}"
            if use_staging:
                log_dir = self.workspace / "data/logs/console" / run_id
                log_dir.mkdir(parents=True, exist_ok=False)
                # Start already checked min_start_free_bytes (2 GiB); allow finalizing/saving even if disk dipped during recording.
                save_target = OutputTarget(target.directory, target.anchor, target.identity, 0)
                staging_target = self.results.prepare(run_id, f"bag-{request.scenario}", save_target)
                run_dir = staging_target.directory / run_id
                run_dir.mkdir(parents=True, exist_ok=False)
                log_file = log_dir / "rosbag.log"
            else:
                run_dir = target.directory / run_id
                run_dir.mkdir(parents=True, exist_ok=False)
                log_dir = run_dir
                log_file = run_dir / "rosbag.log"
            bag_file = run_dir / f"{prefix}.bag"
            self.run_id = run_id
            self.bag_id = run_id
            self.bag_path = None if use_staging else str(bag_file)
            self.manifest_path = None
            self.save_status = "recording"
            self.topics = list(topics)
            self.size_bytes = 0
            self.free_bytes = self.runtime.free_bytes(run_dir)
            self.duration_s = 0.0
            self.low_space_warning = False
            self.warning_detail = None
            self.error = None
            self.stop_event.clear()
            self.phase = "RECORDING"
            self.started_mono = time.monotonic()
            self.worker = threading.Thread(
                target=self._run,
                args=(run_id, log_dir, run_dir, bag_file, log_file, list(topics),
                      request.scenario, request.bag_name or prefix, use_staging),
                daemon=True, name="bag-recorder",
            )
            self.worker.start()
            return self.snapshot()

    def stop(self) -> dict:
        with self.lock:
            if self.worker is not None and not self.stop_event.is_set():
                self.stop_event.set()
                self.phase = "STOPPING"
            return self.snapshot()

    def wait_until_finished(self, timeout: Optional[float] = None):
        with self.lock:
            worker = self.worker
        if worker is not None:
            worker.join(timeout)

    def _current_bag_size(self, bag_file: Path) -> int:
        for candidate in (bag_file, Path(str(bag_file) + ".active")):
            if candidate.is_file():
                try:
                    return candidate.stat().st_size
                except OSError:
                    pass
        return 0

    def _terminate_bag(self, child: subprocess.Popen) -> bool:
        if child.poll() is not None:
            return True
        for sig, wait_s in ((signal.SIGINT, 12.0), (signal.SIGTERM, 4.0), (signal.SIGKILL, 2.0)):
            try:
                os.killpg(child.pid, sig)
            except ProcessLookupError:
                return True
            try:
                child.wait(timeout=wait_s)
                return sig != signal.SIGKILL
            except subprocess.TimeoutExpired:
                continue
        return False

    def _run(self, run_id: str, log_dir: Path, run_dir: Path, bag_file: Path, log_file: Path,
             topics: List[str], scenario: str, display_name: str, use_staging: bool):
        error = None
        auto_stopped_reason = None
        started_iso = datetime.now().astimezone().isoformat()
        try:
            child = self.runtime.spawn_bag(bag_file, topics, log_file)
            with self.lock:
                self.child = child
            while not self.stop_event.wait(0.4):
                if child.poll() is not None:
                    raise RuntimeError(f"rosbag record 意外退出（退出码 {child.returncode}）")
                size = self._current_bag_size(bag_file)
                free = self.runtime.free_bytes(run_dir)
                with self.lock:
                    self.size_bytes = size
                    self.free_bytes = free
                    if free < self.runtime.warn_free_bytes:
                        self.low_space_warning = True
                        self.warning_detail = f"磁盘剩余空间偏低（{free / 1024 ** 3:.2f} GiB）"
                if free < self.runtime.auto_stop_free_bytes:
                    auto_stopped_reason = "磁盘剩余空间低于 1.0 GiB 安全线，已自动优雅停录封包"
                    with self.lock:
                        self.low_space_warning = True
                        self.warning_detail = auto_stopped_reason
                        self.phase = "STOPPING"
                    break
        except Exception as failure:
            error = str(failure) or type(failure).__name__
        finally:
            with self.lock:
                child = self.child
                self.duration_s = max(0.0, time.monotonic() - self.started_mono)
            if child is not None:
                clean = self._terminate_bag(child)
                if not clean and error is None:
                    error = "rosbag record 封包停止超时"
            bag_summary = self.runtime.inspect_bag(bag_file)
            active_leftover = Path(str(bag_file) + ".active").exists()
            if error is None and (bag_summary is None or active_leftover):
                error = "未生成完整可读的 .bag 封包文件（可能仍为 .bag.active 或为空）"
            final_size = self._current_bag_size(bag_file)
            duration_rounded = round(self.duration_s, 2)

            if use_staging and self.results is not None:
                if error is None:
                    try:
                        artifacts = [dict(fingerprint(bag_file), kind="rosbag")]
                        manifest_file = run_dir / "run_manifest.json"
                        record = {
                            "run_id": run_id,
                            "bag_id": run_id,
                            "name": display_name,
                            "scenario": f"bag-{scenario}",
                            "status": "saved",
                            "map_path": str(bag_file),
                            "bag_path": str(bag_file),
                            "manifest_path": str(manifest_file),
                            "size_bytes": final_size,
                            "duration_s": round(self.duration_s, 1),
                        }
                        manifest = dict(
                            record,
                            schema_version=1,
                            started_at=started_iso,
                            stopped_at=datetime.now().astimezone().isoformat(),
                            duration_s=duration_rounded,
                            topics=topics,
                            bag_info=bag_summary,
                            auto_stopped_reason=auto_stopped_reason,
                            artifacts=artifacts,
                            error=None,
                        )
                        write_json(manifest_file, manifest)
                        self.results.register(record)
                    except (OSError, ValueError) as failure:
                        error = str(failure) or type(failure).__name__

                if error is not None:
                    shutil.rmtree(run_dir, ignore_errors=True)
                    decision_index = log_dir / "result-decision.json"
                    if decision_index.is_file():
                        try:
                            decision_index.unlink()
                        except OSError:
                            pass
                    diag_manifest = log_dir / "bag_manifest.json"
                    try:
                        write_json(diag_manifest, {
                            "schema_version": 1,
                            "run_id": run_id,
                            "bag_id": run_id,
                            "scenario": scenario,
                            "started_at": started_iso,
                            "stopped_at": datetime.now().astimezone().isoformat(),
                            "duration_s": duration_rounded,
                            "topics": topics,
                            "bag_path": None,
                            "size_bytes": final_size,
                            "bag_info": bag_summary,
                            "auto_stopped_reason": auto_stopped_reason,
                            "status": "failed",
                            "error": error,
                        })
                    except OSError:
                        pass
                    with self.lock:
                        self.size_bytes = final_size
                        self.bag_path = None
                        self.manifest_path = str(diag_manifest)
                        self.save_status = "failed"
                        self.child = None
                        self.worker = None
                        self.error = error
                        self.phase = "ERROR"
                else:
                    with self.lock:
                        self.size_bytes = final_size
                        self.bag_path = None
                        self.manifest_path = None
                        self.save_status = "awaiting_decision"
                        self.child = None
                        self.worker = None
                        self.error = None
                        self.phase = "IDLE"
            else:
                manifest_file = run_dir / "bag_manifest.json"
                manifest = {
                    "schema_version": 1,
                    "bag_id": run_id,
                    "scenario": scenario,
                    "started_at": started_iso,
                    "stopped_at": datetime.now().astimezone().isoformat(),
                    "duration_s": duration_rounded,
                    "topics": topics,
                    "bag_path": str(bag_file) if error is None else None,
                    "size_bytes": final_size,
                    "bag_info": bag_summary,
                    "auto_stopped_reason": auto_stopped_reason,
                    "status": "failed" if error else "saved",
                    "error": error,
                }
                try:
                    manifest_file.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
                except OSError:
                    pass
                with self.lock:
                    self.size_bytes = final_size
                    self.manifest_path = str(manifest_file)
                    self.save_status = "failed" if error else "saved"
                    if error is None:
                        self.recent.appendleft({
                            "bag_id": run_id,
                            "scenario": scenario,
                            "bag_path": str(bag_file),
                            "manifest_path": str(manifest_file),
                            "size_bytes": final_size,
                            "duration_s": round(self.duration_s, 1),
                        })
                    self.child = None
                    self.worker = None
                    self.error = error
                    self.phase = "ERROR" if error else "IDLE"
