import fcntl
import json
import os
import re
import signal
import subprocess
import threading
import time
from collections import deque
from datetime import datetime
from uuid import uuid4

from .assets import archive_run, prepare_target, preserve_previous, recent_archives
from .results import write_json
from .ros_probe import MINIMUM_HZ


STAGES = (
    ("lidar", ("/rslidar_points",)),
    ("imu", ("/imu/data",)),
    ("adapter", ("/points_fastlio",)),
    ("mapping", ("/Odometry", "/cloud_registered")),
)
ANSI = re.compile(r"\x1b(?:\[[0-?]*[ -/]*[@-~]|\][^\x07\x1b]*(?:\x07|\x1b\\)|[@-_])")
CONTROL = re.compile(r"[\x00-\x08\x0b-\x1f\x7f]")
CLOCK_MESSAGES = ("jump back in time", "imu loop back", "lidar loop back", "Unexpected point time offset")


def clean_log(line):
    return CONTROL.sub("", ANSI.sub("", line))


class Cancelled(Exception):
    pass


class Session:
    def __init__(self, runtime, profile, mapping_stop_timeout=122):
        self.runtime = runtime
        self.profile = profile
        self.mapping_stop_timeout = mapping_stop_timeout
        self.workspace = runtime.workspace
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.changed = threading.Event()
        self.worker = None
        self.children = {}
        self.logs = deque(maxlen=220)
        self.sequence = 0
        self.settings = profile.settings
        self.phase = "IDLE"
        self.step = None
        self.error = None
        self.map_path = None
        self.manifest_path = None
        self.save_status = "idle"
        self.run_id = None
        self.log_directory = None
        self.report_at = 0.0
        self.report = {}
        self.clock_events = deque(maxlen=24)
        self.rviz_revisions = []
        self.rviz_config = None
        self.cloud_preview_path = None
        self.results = None
        self.defer_save = False

    def visualization_path(self):
        with self.lock:
            candidate = self.cloud_preview_path
            log_dir = self.log_directory
        if candidate is None or log_dir is None:
            return None
        try:
            if candidate.is_symlink() or not candidate.is_file():
                return None
            resolved = candidate.resolve()
            if log_dir.resolve() not in resolved.parents:
                return None
            return resolved
        except OSError:
            return None

    def snapshot(self):
        with self.lock:
            live = time.monotonic() - self.report_at < 1.5
            topics = self.report.get("topics", {}) if live else {}
            return {
                "phase": self.phase, "step": self.step, "run_id": self.run_id,
                "error": self.error, "map_path": self.map_path,
                "manifest_path": self.manifest_path, "save_status": self.save_status,
                "topics": {topic: topics.get(topic, {
                    "hz": None, "age": None, "count": 0, "ready": False,
                }) for topic in MINIMUM_HZ},
                "tf": live and bool(self.report.get("tf")),
                "odometry": self.report.get("odometry") if live else None,
                "trajectory": (self.report.get("trajectory") if live
                               else {"points": [], "distance_m": 0.0, "count": 0}),
                "cloud_seq": int(self.report.get("cloud_seq", 0)) if live else 0,
                "cloud_points": int(self.report.get("cloud_points", 0)) if live else 0,
                "has_visualization": self.visualization_path() is not None,
                "rviz": "rviz" in self.children and self.children["rviz"].poll() is None,
                "logs": list(self.logs), "settings": self.settings.model_dump(),
            }

    def preflight(self, settings):
        with self.lock:
            running = self.worker is not None
        if running:
            return False, "已有 S3 会话，请先停止"
        try:
            self._target(settings)
        except (OSError, ValueError) as error:
            return False, str(error)
        return self.runtime.preflight(settings)

    def _target(self, settings):
        return prepare_target(self.workspace, settings.output, self.profile.allowed_output_roots,
                              self.profile.minimum_free_bytes)

    def archives(self):
        return recent_archives(self.workspace, self.profile.allowed_output_roots)

    def start(self, settings):
        with self.lock:
            if self.worker is not None:
                raise RuntimeError("已有 S3 会话")
            self.cancel.clear()
            self.logs.clear()
            self.report_at = 0.0
            self.settings = settings
            self.run_id = datetime.now().strftime("%Y%m%d_%H%M%S_") + uuid4().hex[:10]
            self.log_directory = self.workspace / "data/logs/console" / self.run_id
            self.cloud_preview_path = self.log_directory / "s3_cloud_preview.json"
            self.error = self.map_path = None
            self.manifest_path = None
            self.save_status = "pending"
            self.clock_events.clear()
            self.rviz_revisions.clear()
            self.rviz_config = None
            self.phase, self.step = "PREFLIGHT", "preflight"
            self.worker = threading.Thread(target=self._run, name="s3-session", daemon=True)
            self.worker.start()
            return self.snapshot()

    def stop(self, defer_save=False):
        with self.lock:
            if self.worker is not None and not self.cancel.is_set():
                self.defer_save = defer_save
                self.cancel.set()
                self.changed.set()
                self.phase, self.step = "STOPPING_SAVING", "stopping"
            return self.snapshot()

    def _result_target(self, target, allow_defer=True):
        if self.defer_save and self.results is not None and allow_defer:
            return self.results.prepare(self.run_id, getattr(self, "active_scenario", "s3"), target)
        return target

    def _finish_result(self, record, cleanup_sources=(), allow_defer=True):
        if self.defer_save and self.results is not None and allow_defer:
            self.results.register(record)
            # Move ownership of generated exports to the immutable pending copy.
            # Keep runtime diagnostics and everything outside this run untouched.
            for source in cleanup_sources:
                if source.is_file() and not source.is_symlink() and self.log_directory in source.parents:
                    if source.resolve() == source:
                        try:
                            source.unlink()
                        except OSError as error:
                            self._add_log("console", "结果已暂存，本轮导出副本清理失败：{}".format(error))
            with self.lock:
                self.map_path = self.manifest_path = None
                self.save_status = "awaiting_decision"
            self._add_log("console", "本轮结果已暂存，请选择保存结果、丢弃或稍后处理")
        else:
            with self.lock:
                self.map_path = record.get("map_path")
                self.manifest_path = record["manifest_path"]
                self.save_status = record["status"]
            try:
                write_json(self.log_directory / "archive.json", record)
            except OSError as error:
                self._add_log("console", "归档成功，历史索引写入失败：{}".format(error))
            self._add_log("console", "已归档 {}".format(self.manifest_path))

    def wait_until_finished(self, timeout=None):
        with self.lock:
            worker = self.worker
        if worker is not None:
            worker.join(timeout)

    def toggle_rviz(self):
        with self.lock:
            if self.phase != "RUNNING" or self.cancel.is_set():
                raise RuntimeError("请先等待 S3 运行就绪")
            previous = self.children.get("rviz")
            if previous is not None and previous.poll() is None:
                self._stop_rviz(previous)
            else:
                self._start_rviz(self.runtime.rviz_command(self.rviz_config))
            return self.snapshot()

    def apply_rviz(self, settings):
        with self.lock:
            if self.phase != "RUNNING" or self.cancel.is_set():
                raise RuntimeError("请先等待 S3 运行就绪")
            cfg_dir = self.log_directory / "cfg"
            path = cfg_dir / ("rviz-{}.rviz".format(uuid4().hex[:10]))
            self.runtime.make_rviz_config(path, settings)
            previous = self.children.get("rviz")
            if previous is not None and previous.poll() is None:
                command = self.runtime.rviz_command(path)
                self._stop_rviz(previous)
                self._start_rviz(command)
            self.rviz_config = path
            self.settings = self.settings.model_copy(update={"rviz": settings})
            self.rviz_revisions.append({"file": path.name, "settings": settings.model_dump()})
            self._add_log("console", "已应用 RViz 显示参数")
            return self.snapshot()

    def _stop_rviz(self, child):
        self._terminate(child, 4, False)
        if child.poll() is None:
            raise RuntimeError("RViz 未退出，保留当前窗口")
        del self.children["rviz"]

    def _start_rviz(self, command):
        child = self._spawn("rviz", command)
        try:
            status = child.wait(timeout=0.25)
        except subprocess.TimeoutExpired:
            return
        raise RuntimeError("RViz 启动退出（{}），请查看 RViz 日志".format(status))

    def _add_log(self, name, line):
        line = clean_log(line)
        if not line.strip():
            return
        with self.lock:
            self.sequence += 1
            self.logs.append({"seq": self.sequence, "process": name, "line": line[:2000]})
            if any(marker in line for marker in CLOCK_MESSAGES):
                self.clock_events.append({"process": name, "line": line[:2000]})

    def _read(self, name, child, directory):
        try:
            with child.stdout, (directory / (name + ".log")).open("a", encoding="utf-8") as stream:
                for line in child.stdout:
                    if name == "probe" and line.startswith("{"):
                        try:
                            report = json.loads(line)
                            with self.lock:
                                self.report = report
                                self.report_at = time.monotonic()
                            self.changed.set()
                            continue
                        except json.JSONDecodeError:
                            pass
                    stream.write(line)
                    stream.flush()
                    self._add_log(name, line.rstrip())
        except OSError as error:
            self._add_log(name, str(error))

    def _spawn(self, name, command):
        child = self.runtime.spawn(command, self.settings, self.log_directory)
        with self.lock:
            self.children[name] = child
        threading.Thread(target=self._read, args=(name, child, self.log_directory), daemon=True).start()
        self._add_log("console", "已启动 {}，PID {}".format(name, child.pid))
        return child

    def _check_children(self):
        with self.lock:
            for name, child in self.children.items():
                if name != "rviz" and child.poll() is not None:
                    raise RuntimeError("{} 已退出，退出码 {}".format(name, child.returncode))
        if self.cancel.is_set():
            raise Cancelled()

    def _wait_for(self, predicate, label):
        deadline = time.monotonic() + self.profile.startup_timeout
        while True:
            self._check_children()
            if predicate():
                return
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise RuntimeError("等待 {} 就绪超时".format(label))
            self.changed.wait(min(remaining, 0.25))
            self.changed.clear()

    def _topic_ready(self, topics, needs_tf):
        state = self.snapshot()
        return all(state["topics"][topic]["ready"] for topic in topics) and (
            not needs_tf or state["tf"])

    @staticmethod
    def _terminate(child, timeout, launch):
        if child.poll() is not None:
            return True
        try:
            if launch:
                child.send_signal(signal.SIGINT)
            else:
                os.killpg(child.pid, signal.SIGINT)
            child.wait(timeout=timeout)
            return True
        except ProcessLookupError:
            return True
        except subprocess.TimeoutExpired:
            try:
                os.killpg(child.pid, signal.SIGTERM)
                child.wait(timeout=6)
            except ProcessLookupError:
                pass
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait(timeout=2)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    pass
            return False

    def _start_stages(self, commands):
        if not self.runtime.master_online():
            self._spawn("master", self.runtime.master_command())
            self._wait_for(self.runtime.master_online, "ROS Master")
        else:
            self._add_log("console", "复用已有 ROS Master")
        self._check_children()
        self._spawn("probe", commands["probe"])
        for name, topics in STAGES:
            with self.lock:
                self._check_children()
                self.phase, self.step = "STARTING", name
            if name == "mapping":
                self.prepared_outputs = preserve_previous(self.workspace, self.run_id)
            self._check_children()
            self._spawn(name, commands[name])
            self._wait_for(lambda: self._topic_ready(topics, name == "mapping"), "、".join(topics))

    def _shutdown(self, ready):
        with self.lock:
            self.phase, self.step = "STOPPING_SAVING", "stopping"
        failures = []
        for name in ("rviz", "mapping", "adapter", "imu", "lidar", "probe", "master"):
            with self.lock:
                child = self.children.get(name)
            if child is None:
                continue
            if name == "mapping" and ready:
                with self.lock:
                    if self.settings.mapping.save_pcd:
                        self.step, self.save_status = "saving", "saving"
            self._add_log("console", "正在停止 {}".format(name))
            timeout = self.mapping_stop_timeout if name == "mapping" else 10
            try:
                if not self._terminate(child, timeout, name in ("master", "lidar", "imu", "mapping")):
                    failures.append("{} 正常停止超时".format(name))
            except (OSError, subprocess.SubprocessError) as error:
                failures.append("{} 停止失败：{}".format(name, error))
            finally:
                with self.lock:
                    del self.children[name]
        if failures:
            raise RuntimeError("；".join(failures))
        if ready:
            with self.lock:
                self.step = "archiving"
                manifest = {
                    "scenario": "s3",
                    "started_at": self.started_at,
                    "stopped_at": datetime.now().astimezone().isoformat(),
                    "settings": self.settings.model_dump(),
                    "effective_ros_params": self.effective_ros_params,
                    "rviz_revisions": list(self.rviz_revisions),
                    "clock_events": list(self.clock_events),
                    "log_directory": str(self.log_directory),
                }
            try:
                record, warnings = archive_run(self.workspace, self.run_id, self.settings,
                                               self._result_target(self.output_target), self.prepared_outputs, manifest)
            except (OSError, ValueError) as error:
                try:
                    (self.log_directory / "archive-error.log").write_text(str(error) + "\n", encoding="utf-8")
                except OSError as log_error:
                    self._add_log("console", "归档诊断写入失败：{}".format(log_error))
                raise
            self._finish_result(record)
            for warning in warnings:
                self._add_log("console", warning)

    def _run(self):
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
                raise RuntimeError("已有 FAST-LIO2 启动会话持有资源锁") from conflict
            self._check_children()
            self.output_target = self._target(self.settings)
            ok, detail = self.runtime.preflight(self.settings)
            self._add_log("preflight", detail)
            (self.log_directory / "preflight.log").write_text(detail + "\n", encoding="utf-8")
            if not ok:
                raise RuntimeError(detail or "S3 预检失败")
            cfg_dir = self.log_directory / "cfg"
            cfg_dir.mkdir()
            self.effective_ros_params = self.runtime.prepare_config(cfg_dir, self.settings)
            self.rviz_config = cfg_dir / "runtime.rviz"
            self.rviz_revisions.append({"file": self.rviz_config.name, "settings": self.settings.rviz.model_dump()})
            self.started_at = datetime.now().astimezone().isoformat()
            self._start_stages(self.runtime.stage_commands(self.settings, cfg_dir))
            with self.lock:
                self._check_children()
                self.phase, self.step = "RUNNING", "mapping"
            ready = True
            while True:
                self._check_children()
                self.cancel.wait(0.25)
        except Cancelled:
            pass
        except Exception as failure:
            error = str(failure) or type(failure).__name__
        finally:
            try:
                self._shutdown(ready and error is None)
            except Exception as failure:
                detail = str(failure) or type(failure).__name__
                error = "{}；{}".format(error, detail) if error else detail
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
                    self.report_at = 0.0
                    self.worker = None
                    if error:
                        self._add_log("console", error)
