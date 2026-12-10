"""S0 ZED 2i stereo intrinsic calibration service wrapping src/orb_slam3_ros/calibrate."""
import json
import os
import re
import signal
import subprocess
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Literal, Optional
from uuid import uuid4

from pydantic import BaseModel, ConfigDict, Field, StrictInt, field_validator, model_validator

from .session import clean_log
from .vision import ZED2I_SN30889677_CALIB, detect_zed_serial_numbers


BOARD_PRESETS: List[dict] = [
    {"id": "11x8_15", "label": "11×8 · 15mm（默认）", "board_cols": 11, "board_rows": 8, "square_mm": 15.0},
    {"id": "9x6_25", "label": "9×6 · 25mm", "board_cols": 9, "board_rows": 6, "square_mm": 25.0},
    {"id": "8x6_20", "label": "8×6 · 20mm", "board_cols": 8, "board_rows": 6, "square_mm": 20.0},
    {"id": "7x5_30", "label": "7×5 · 30mm", "board_cols": 7, "board_rows": 5, "square_mm": 30.0},
]


class CalibStartSettings(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    board_cols: StrictInt = Field(11, ge=4, le=30)
    board_rows: StrictInt = Field(8, ge=3, le=25)
    square_mm: float = Field(15.0, ge=3.0, le=200.0)
    camera_resolution: Literal["VGA", "HD720", "HD1080", "HD2K"] = "HD720"
    camera_fps: Literal[15, 30, 60, 100] = 30
    serial_number: StrictInt = Field(0, ge=0, le=999999999)
    auto_interval: float = Field(0.0, ge=0.0, le=15.0)
    calib_name: Optional[str] = Field(None, max_length=48)

    @field_validator("calib_name")
    @classmethod
    def valid_name(cls, value):
        if value is None or not value.strip():
            return None
        cleaned = value.strip()
        if not re.fullmatch(r"[\w-][\w .-]*", cleaned):
            raise ValueError("标定名称只允许文字、数字、空格、点、短横线和下划线")
        return cleaned

    @model_validator(mode="after")
    def validate_modes(self):
        preset = ZED2I_SN30889677_CALIB[self.camera_resolution]
        if self.camera_fps not in preset["fps_options"]:
            allowed = "/".join(str(v) for v in preset["fps_options"])
            raise ValueError(f"分辨率 {self.camera_resolution} 不支持 {self.camera_fps} FPS（支持 {allowed} FPS）")
        if 0.0 < self.auto_interval < 0.5:
            raise ValueError("自动采集间隔需为 0（手动）或 ≥ 0.5 秒")
        return self


class CalibActionRequest(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    action: Literal["capture", "delete_last", "set_auto"]
    auto_interval: Optional[float] = Field(None, ge=0.0, le=15.0)


def parse_stereo_calib_yaml(calib_yaml: Path, slam_yaml: Path) -> dict:
    """Parse OpenCV stereo_calib.yaml produced by calibrate.cc into structured JSON telemetry."""
    import cv2
    import numpy as np

    fs = cv2.FileStorage(str(calib_yaml), cv2.FILE_STORAGE_READ)
    if not fs.isOpened():
        raise RuntimeError(f"无法解析标定结果文件：{calib_yaml}")
    try:
        k_l = fs.getNode("K_left").mat()
        d_l = fs.getNode("D_left").mat()
        k_r = fs.getNode("K_right").mat()
        d_r = fs.getNode("D_right").mat()
        t_vec = fs.getNode("T").mat()
        p1 = fs.getNode("P1").mat()
        p2 = fs.getNode("P2").mat()
        if any(m is None for m in (k_l, d_l, k_r, d_r, t_vec, p1, p2)):
            raise RuntimeError("标定输出缺少必要的相机矩阵（K/D/T/P1/P2）")

        rms_l = float(fs.getNode("rms_left").real())
        rms_r = float(fs.getNode("rms_right").real())
        rms_s = float(fs.getNode("rms_stereo").real())
        baseline_m = float(np.linalg.norm(t_vec))
        d_l_flat = [round(float(v), 6) for v in d_l.ravel().tolist()]
        d_r_flat = [round(float(v), 6) for v in d_r.ravel().tolist()]
        quality = "good" if rms_s < 0.5 else ("warn" if rms_s < 1.0 else "bad")
        return {
            "image_width": int(fs.getNode("image_width").real()),
            "image_height": int(fs.getNode("image_height").real()),
            "board_cols": int(fs.getNode("board_cols").real()),
            "board_rows": int(fs.getNode("board_rows").real()),
            "square_mm": round(float(fs.getNode("square_size_m").real()) * 1000.0, 3),
            "num_images": int(fs.getNode("num_images").real()),
            "rms_left": round(rms_l, 4),
            "rms_right": round(rms_r, 4),
            "rms_stereo": round(rms_s, 4),
            "quality": quality,
            "baseline_mm": round(baseline_m * 1000.0, 3),
            "left": {
                "fx": round(float(k_l[0, 0]), 4),
                "fy": round(float(k_l[1, 1]), 4),
                "cx": round(float(k_l[0, 2]), 4),
                "cy": round(float(k_l[1, 2]), 4),
                "dist": d_l_flat,
            },
            "right": {
                "fx": round(float(k_r[0, 0]), 4),
                "fy": round(float(k_r[1, 1]), 4),
                "cx": round(float(k_r[0, 2]), 4),
                "cy": round(float(k_r[1, 2]), 4),
                "dist": d_r_flat,
            },
            "rectified": {
                "fx": round(float(p1[0, 0]), 4),
                "fy": round(float(p1[1, 1]), 4),
                "cx": round(float(p1[0, 2]), 4),
                "cy": round(float(p1[1, 2]), 4),
                "bf": round(abs(float(p2[0, 3])), 4),
            },
            "calib_yaml_path": str(calib_yaml),
            "slam_yaml_path": str(slam_yaml),
        }
    finally:
        fs.release()


def recent_calibrations(workspace: Path, limit: int = 10) -> List[dict]:
    root = workspace.resolve() / "data/calibration/zed2i"
    if not root.is_dir():
        return []
    records = []
    for summary_path in sorted(root.glob("*/calib_summary.json"), reverse=True):
        if summary_path.is_symlink() or not summary_path.is_file():
            continue
        try:
            data = json.loads(summary_path.read_text(encoding="utf-8"))
            records.append(data)
        except (OSError, ValueError):
            continue
        if len(records) >= limit:
            break
    return records


class CalibrationRuntime:
    def __init__(self, workspace: Path):
        self.workspace = workspace.resolve()

    def capture_binary(self) -> Path:
        return self.workspace / "src/orb_slam3_ros/calibrate/build/capture"

    def calibrate_binary(self) -> Path:
        return self.workspace / "src/orb_slam3_ros/calibrate/build/calibrate"

    def detect_serials(self) -> List[int]:
        return detect_zed_serial_numbers()

    def check_ready(self, settings: CalibStartSettings):
        if not self.capture_binary().is_file():
            raise RuntimeError("未找到 ZED 2i 采集程序 src/orb_slam3_ros/calibrate/build/capture，请先编译 calibrate 工具")
        if not self.calibrate_binary().is_file():
            raise RuntimeError("未找到双目标定程序 src/orb_slam3_ros/calibrate/build/calibrate，请先编译 calibrate 工具")
        if not Path("/usr/local/zed").is_dir():
            raise RuntimeError("未检测到 ZED SDK (/usr/local/zed)")
        serials = self.detect_serials()
        if not serials:
            raise RuntimeError("未检测到已连接的 ZED 2i 相机（USB VID 2b03），请检查 USB 3.0 连接")
        if settings.serial_number > 0 and settings.serial_number not in serials:
            raise RuntimeError(f"未检测到指定序列号 SN={settings.serial_number} 的 ZED 2i（当前检测到：{serials}）")

    def spawn_capture(self, settings: CalibStartSettings, images_dir: Path, preview_path: Path):
        cmd = [
            str(self.capture_binary()),
            "--cols", str(settings.board_cols),
            "--rows", str(settings.board_rows),
            "--out", str(images_dir),
            "--resolution", settings.camera_resolution,
            "--fps", str(settings.camera_fps),
            "--serial", str(settings.serial_number),
            "--headless",
            "--preview-out", str(preview_path),
            "--auto-interval", str(settings.auto_interval),
        ]
        env = dict(os.environ)
        env.pop("CONSOLE_PIN", None)
        return subprocess.Popen(
            cmd,
            cwd=self.workspace,
            env=env,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            encoding="utf-8",
            errors="replace",
            start_new_session=True,
        )

    def run_calibrate(self, settings: CalibStartSettings, images_dir: Path,
                      out_calib: Path, out_slam: Path) -> subprocess.CompletedProcess:
        square_m = settings.square_mm / 1000.0
        cmd = [
            str(self.calibrate_binary()),
            "--cols", str(settings.board_cols),
            "--rows", str(settings.board_rows),
            "--square", f"{square_m:.6f}",
            "--img", str(images_dir),
            "--out-calib", str(out_calib),
            "--out-slam", str(out_slam),
        ]
        env = dict(os.environ)
        env.pop("CONSOLE_PIN", None)
        return subprocess.run(
            cmd,
            cwd=self.workspace,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            encoding="utf-8",
            errors="replace",
            timeout=180,
        )


class CalibrationSession:
    """Managed S0 ZED 2i chessboard capture & stereo calibration workflow."""

    def __init__(self, runtime: CalibrationRuntime):
        self.runtime = runtime
        self.workspace = runtime.workspace
        self.lock = threading.RLock()
        self.worker: Optional[threading.Thread] = None
        self.children: Dict[str, subprocess.Popen] = {}
        self.phase: Literal["IDLE", "CAPTURING", "CALIBRATING", "DONE", "ERROR"] = "IDLE"
        self.run_id: Optional[str] = None
        self.run_dir: Optional[Path] = None
        self.images_dir: Optional[Path] = None
        self.preview_path: Optional[Path] = None
        self.settings = CalibStartSettings()
        self.status: dict = {}
        self.status_at: float = 0.0
        self.last_event: Optional[dict] = None
        self.result: Optional[dict] = None
        self.error: Optional[str] = None
        self.logs: deque = deque(maxlen=200)
        self.seq = 0
        self._stop_requested = threading.Event()
        self._compute_requested = threading.Event()

    def _add_log(self, process: str, line: str):
        cleaned = clean_log(line).strip()
        if not cleaned:
            return
        with self.lock:
            self.seq += 1
            self.logs.append({"seq": self.seq, "process": process, "line": cleaned[:2000]})

    def info(self) -> dict:
        return {
            "detected_serial_numbers": self.runtime.detect_serials(),
            "zed_sdk_ready": Path("/usr/local/zed").is_dir(),
            "capture_ready": self.runtime.capture_binary().is_file(),
            "calibrate_ready": self.runtime.calibrate_binary().is_file(),
            "resolution_presets": ZED2I_SN30889677_CALIB,
            "board_presets": BOARD_PRESETS,
            "recent": recent_calibrations(self.workspace),
        }

    def preview_image_path(self) -> Optional[Path]:
        with self.lock:
            candidate = self.preview_path
            run_dir = self.run_dir
        if candidate is None or run_dir is None:
            return None
        try:
            if candidate.is_symlink() or not candidate.is_file():
                return None
            resolved = candidate.resolve()
            if run_dir.resolve() not in resolved.parents:
                return None
            return resolved
        except OSError:
            return None

    def snapshot(self) -> dict:
        with self.lock:
            live = self.phase == "CAPTURING" and (time.monotonic() - self.status_at < 3.0)
            st = dict(self.status) if self.status else {}
            saved = int(st.get("saved", 0))
            if self.images_dir and (self.images_dir / "left").is_dir():
                disk_count = len(list((self.images_dir / "left").glob("*.png")))
                if disk_count != saved and not live:
                    saved = disk_count
            return {
                "scenario": "calib",
                "phase": self.phase,
                "run_id": self.run_id,
                "run_dir": str(self.run_dir or ""),
                "settings": self.settings.model_dump(),
                "detected_serial_number": st.get("sn"),
                "width": st.get("width"),
                "height": st.get("height"),
                "fps": st.get("fps"),
                "found_left": bool(st.get("found_left")) if live else False,
                "found_right": bool(st.get("found_right")) if live else False,
                "saved_pairs": saved,
                "preview_seq": int(st.get("preview_seq", 0)),
                "has_preview": self.preview_image_path() is not None,
                "auto_interval": float(st.get("auto_interval", self.settings.auto_interval)),
                "last_event": dict(self.last_event) if self.last_event else None,
                "result": dict(self.result) if self.result else None,
                "error": self.error,
                "logs": list(self.logs),
            }

    def start(self, settings: CalibStartSettings) -> dict:
        with self.lock:
            if self.worker is not None:
                raise RuntimeError("已有 ZED 2i 标定会话正在运行")
            self.runtime.check_ready(settings)
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            slug = f"{settings.calib_name}-" if settings.calib_name else ""
            run_id = f"calib_{stamp}_{uuid4().hex[:6]}"
            run_dir = self.workspace / "data/calibration/zed2i" / f"{slug}{run_id}"
            images_dir = run_dir / "images"
            (images_dir / "left").mkdir(parents=True, exist_ok=True)
            (images_dir / "right").mkdir(parents=True, exist_ok=True)

            self._stop_requested.clear()
            self._compute_requested.clear()
            self.settings = settings
            self.run_id = run_id
            self.run_dir = run_dir
            self.images_dir = images_dir
            self.preview_path = run_dir / "capture_preview.jpg"
            self.status = {}
            self.status_at = 0.0
            self.last_event = None
            self.result = None
            self.error = None
            self.logs.clear()
            self.phase = "CAPTURING"
            self._add_log(
                "calib",
                f"启动 ZED 2i 标定采集：棋盘格 {settings.board_cols}×{settings.board_rows}，"
                f"方格 {settings.square_mm} mm，{settings.camera_resolution}@{settings.camera_fps}fps",
            )
            self.worker = threading.Thread(target=self._run_worker, daemon=True, name="zed-calib")
            self.worker.start()
            return self.snapshot()

    def action(self, request: CalibActionRequest) -> dict:
        with self.lock:
            if self.phase != "CAPTURING":
                raise RuntimeError("当前未处于标定图像采集状态")
            child = self.children.get("capture")
            if child is None or child.poll() is not None or child.stdin is None:
                raise RuntimeError("标定采集进程未就绪")
            if request.action == "capture":
                line = "capture\n"
            elif request.action == "delete_last":
                line = "delete_last\n"
            else:
                val = 0.0 if request.auto_interval is None else float(request.auto_interval)
                if 0.0 < val < 0.5:
                    raise RuntimeError("自动采集间隔需为 0 或 ≥ 0.5 秒")
                line = f"auto {val:.2f}\n"
            try:
                child.stdin.write(line)
                child.stdin.flush()
            except OSError as exc:
                raise RuntimeError(f"发送采集指令失败：{exc}") from exc
            return self.snapshot()

    def compute(self) -> dict:
        with self.lock:
            if self.phase == "CAPTURING":
                saved = self.snapshot()["saved_pairs"]
                if saved < 6:
                    raise RuntimeError(f"有效双目标定图不足（当前 {saved} 对，至少需要 6 对，建议 15–30 对）")
                self._compute_requested.set()
                child = self.children.get("capture")
                if child is not None and child.poll() is None and child.stdin is not None:
                    try:
                        child.stdin.write("quit\n")
                        child.stdin.flush()
                    except OSError:
                        pass
                return self.snapshot()
            raise RuntimeError("仅可在标定采集阶段触发内参计算")

    def stop(self) -> dict:
        with self.lock:
            if self.worker is None:
                return self.snapshot()
            self._stop_requested.set()
            child = self.children.get("capture")
            if child is not None and child.poll() is None:
                try:
                    if child.stdin is not None:
                        child.stdin.write("quit\n")
                        child.stdin.flush()
                except OSError:
                    pass
                try:
                    os.killpg(child.pid, signal.SIGINT)
                except OSError:
                    pass
            return self.snapshot()

    def wait_until_finished(self, timeout: Optional[float] = None):
        with self.lock:
            worker = self.worker
        if worker is not None:
            worker.join(timeout)

    def _terminate_capture(self, child: subprocess.Popen):
        if child.poll() is None:
            try:
                if child.stdin is not None:
                    child.stdin.write("quit\n")
                    child.stdin.flush()
            except OSError:
                pass
            for sig, wait_s in ((signal.SIGINT, 4), (signal.SIGTERM, 2), (signal.SIGKILL, 1)):
                if child.poll() is not None:
                    break
                try:
                    os.killpg(child.pid, sig)
                    child.wait(timeout=wait_s)
                except (ProcessLookupError, subprocess.TimeoutExpired, OSError):
                    pass
        for stream in (child.stdin, child.stdout):
            if stream is not None:
                try:
                    stream.close()
                except OSError:
                    pass

    def _run_worker(self):
        error: Optional[str] = None
        child: Optional[subprocess.Popen] = None
        try:
            child = self.runtime.spawn_capture(self.settings, self.images_dir, self.preview_path)
            with self.lock:
                self.children["capture"] = child
            assert child.stdout is not None
            for raw_line in child.stdout:
                line = raw_line.strip()
                if not line:
                    continue
                if line.startswith("{"):
                    try:
                        msg = json.loads(line)
                    except ValueError:
                        self._add_log("capture", line)
                        continue
                    mtype = msg.get("type")
                    if mtype == "status":
                        with self.lock:
                            self.status = msg
                            self.status_at = time.monotonic()
                        continue
                    if mtype == "event":
                        with self.lock:
                            self.last_event = msg
                            if "saved" in msg:
                                self.status["saved"] = int(msg["saved"])
                        self._add_log("capture", str(msg.get("message", "")))
                        continue
                self._add_log("capture", line)
            rc = child.wait(timeout=5)
            with self.lock:
                self.children.pop("capture", None)
            if self._stop_requested.is_set():
                with self.lock:
                    self.phase = "IDLE"
                    self.error = None
                return
            if not self._compute_requested.is_set():
                if rc != 0:
                    raise RuntimeError(f"ZED 2i 标定采集进程异常退出（退出码 {rc}），请检查相机占用与 USB 连接")
                with self.lock:
                    self.phase = "IDLE"
                return

            # Stage 2: run calibrate.cc binary on collected stereo RAW pairs
            with self.lock:
                self.phase = "CALIBRATING"
            self._add_log("calibrate", "已释放 ZED 2i 相机，开始执行 OpenCV 双目标定计算...")
            out_calib = self.run_dir / "stereo_calib.yaml"
            out_slam = self.run_dir / "orb_slam3_ready.yaml"
            proc = self.runtime.run_calibrate(self.settings, self.images_dir, out_calib, out_slam)
            for line in (proc.stdout or "").splitlines():
                self._add_log("calibrate", line)
            if proc.returncode != 0 or not out_calib.is_file():
                raise RuntimeError("双目标定计算失败，请查看标定日志（确认棋盘格角点参数与采集清晰度）")

            parsed = parse_stereo_calib_yaml(out_calib, out_slam)
            summary = {
                "run_id": self.run_id,
                "name": self.settings.calib_name or self.run_id,
                "calib_name": self.settings.calib_name,
                "created_at": datetime.now().astimezone().isoformat(),
                "serial_number": self.status.get("sn"),
                "camera_resolution": self.settings.camera_resolution,
                "camera_fps": self.settings.camera_fps,
                **parsed,
            }
            (self.run_dir / "calib_summary.json").write_text(
                json.dumps(summary, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            with self.lock:
                self.result = summary
                self.phase = "DONE"
                self.error = None
            self._add_log(
                "calibrate",
                f"标定完成：Stereo RMS={summary['rms_stereo']} px，Baseline={summary['baseline_mm']} mm",
            )
        except Exception as exc:
            error = str(exc) or type(exc).__name__
            self._add_log("calib", error)
            with self.lock:
                self.phase = "ERROR"
                self.error = error
        finally:
            if child is not None:
                self._terminate_capture(child)
            with self.lock:
                self.children.clear()
                self.worker = None
