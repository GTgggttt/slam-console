"""Inspect and safely terminate user-confirmed external ROS processes."""
import os
import signal
import time
from pathlib import Path
from typing import List

from pydantic import BaseModel, ConfigDict, Field, StrictInt


ALLOWED_ROLES = {
    "roscore": "roscore",
    "rosmaster": "rosmaster",
    "rosout": "rosout",
    "roslaunch": "roslaunch",
    "rslidar_sdk_node": "rslidar_sdk",
    "serial_node": "hipnuc_imu",
    "helios_to_fastlio.py": "helios_adapter",
    "fastlio_mapping": "fast_lio",
    "fastlivo_mapping": "fast_livo2",
    "scout_base_node": "scout_base",
    "ekf_localization_node": "robot_localization",
    "cartographer_node": "cartographer",
    "cartographer_occupancy_grid_node": "cartographer_grid",
    "pointcloud_to_laserscan_node": "pointcloud_to_laserscan",
    "map_server": "map_server",
    "amcl": "amcl",
    "move_base": "move_base",
    "zed2i_live_stereo": "orb_slam3",
    "zed2i_live_stereo_inertial": "orb_slam3_inertial",
    "semantic_seg_node": "orb_slam3_semantic",
    "vins_node": "vins_estimator",
    "loop_fusion_node": "vins_loop_fusion",
    "run_live.py": "vins_live_runner",
    "rosbag": "rosbag",
    "record": "rosbag_record",
}


class TakeoverTarget(BaseModel):
    model_config = ConfigDict(extra="forbid")
    pid: StrictInt = Field(gt=1)
    start_time: StrictInt = Field(gt=0)


class TakeoverRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    confirm: bool = False
    targets: List[TakeoverTarget] = Field(min_length=1, max_length=32)


def _match_role(argv):
    for token in argv[:4]:
        name = Path(token).name
        if name in ALLOWED_ROLES:
            if name == "record" and not any("rosbag" in part for part in argv[:3]):
                continue
            return ALLOWED_ROLES[name]
    return None


def _inspect_pid(pid, proc_root=Path("/proc")):
    entry = proc_root / str(pid)
    try:
        raw_cmdline = (entry / "cmdline").read_bytes()
        raw_stat = (entry / "stat").read_text(encoding="utf-8", errors="replace")
        raw_status = (entry / "status").read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None
    if not raw_cmdline:
        return None
    argv = [part.decode("utf-8", errors="replace") for part in raw_cmdline.rstrip(b"\x00").split(b"\x00") if part]
    if not argv:
        return None
    role = _match_role(argv)
    if role is None:
        return None
    end_comm = raw_stat.rfind(")")
    if end_comm < 0:
        return None
    fields = raw_stat[end_comm + 2:].split()
    if len(fields) < 20:
        return None
    try:
        start_time = int(fields[19])
    except ValueError:
        return None
    uid = None
    for line in raw_status.splitlines():
        if line.startswith("Uid:"):
            parts = line.split()
            if len(parts) >= 2 and parts[1].isdigit():
                uid = int(parts[1])
            break
    if uid is None:
        return None
    current_uid = os.getuid()
    same_owner = uid == current_uid
    cmdline = " ".join(argv)[:240]
    return {
        "pid": pid,
        "start_time": start_time,
        "uid": uid,
        "role": role,
        "cmdline": cmdline,
        "takeable": same_owner,
        "reason": None if same_owner else "非当前登录用户所有的进程，禁止自动接管",
    }


def list_external_conflicts(excluded_pids=frozenset(), proc_root=Path("/proc")):
    excluded = set(excluded_pids) | {os.getpid()}
    conflicts = []
    try:
        entries = sorted(proc_root.iterdir(), key=lambda item: int(item.name) if item.name.isdigit() else 0)
    except OSError:
        return conflicts
    for item in entries:
        if not item.name.isdigit():
            continue
        pid = int(item.name)
        if pid <= 1 or pid in excluded:
            continue
        info = _inspect_pid(pid, proc_root=proc_root)
        if info is not None:
            conflicts.append(info)
    return conflicts


def takeover_external_conflicts(request: TakeoverRequest, excluded_pids=frozenset(),
                                proc_root=Path("/proc"), kill_fn=os.kill):
    if not request.confirm:
        raise ValueError("必须显式确认接管操作")
    excluded = set(excluded_pids) | {os.getpid()}
    verified = []
    for target in request.targets:
        if target.pid in excluded:
            raise RuntimeError(f"PID {target.pid} 属于当前控制台会话，拒绝按外部冲突终止")
        info = _inspect_pid(target.pid, proc_root=proc_root)
        if info is None:
            continue
        if info["start_time"] != target.start_time:
            raise RuntimeError(f"PID {target.pid} 进程身份已变化，拒绝接管")
        if not info["takeable"]:
            raise RuntimeError(f"PID {target.pid} 归属校验未通过：{info['reason']}")
        verified.append(info)

    stopped = []
    for info in verified:
        pid = info["pid"]
        try:
            kill_fn(pid, signal.SIGINT)
        except ProcessLookupError:
            stopped.append(pid)
            continue
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            current = _inspect_pid(pid, proc_root=proc_root)
            if current is None or current["start_time"] != info["start_time"]:
                stopped.append(pid)
                break
            time.sleep(0.05)
        else:
            current = _inspect_pid(pid, proc_root=proc_root)
            if current is not None and current["start_time"] == info["start_time"]:
                try:
                    kill_fn(pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                time.sleep(0.15)
            after = _inspect_pid(pid, proc_root=proc_root)
            if after is not None and after["start_time"] == info["start_time"]:
                raise RuntimeError(f"PID {pid} ({info['role']}) 未在超时内优雅退出")
            stopped.append(pid)
    return {"stopped_pids": stopped, "remaining": list_external_conflicts(excluded, proc_root=proc_root)}
