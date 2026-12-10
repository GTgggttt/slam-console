"""Report S7 (FAST-LIVO2 pure LIO) attributed topic and TF readiness over stdout."""
import json
import math
import os
import sys
import time
import xmlrpc.client
from collections import deque
from pathlib import Path
from threading import Lock
from typing import Dict, Iterable, List, Optional, Tuple

if __package__:
    from .ros_probe import finite_pose
else:
    from ros_probe import finite_pose


LIVO_MINIMUM_HZ: Dict[str, int] = {
    "/rslidar_points": 3,
    "/imu/data": 25,
    "/fast_livo2/odometry": 1,
    "/fast_livo2/cloud_registered": 1,
}

def mapping_node_name(run_id: str) -> str:
    return f"laserMapping_{run_id}"


def livo_publishers(run_id: str) -> Dict[str, str]:
    mapper = "/fast_livo2/" + mapping_node_name(run_id)
    return {"/rslidar_points": "/rslidar_sdk_node", "/imu/data": "/hipnuc_serial",
            "/fast_livo2/odometry": mapper, "/fast_livo2/cloud_registered": mapper}


class _ProbeTransport(xmlrpc.client.Transport):
    def __init__(self, timeout: float = 0.15):
        super().__init__()
        self.timeout = timeout

    def make_connection(self, host):
        conn = super().make_connection(host)
        conn.timeout = self.timeout
        return conn


def read_proc_stat(pid: int, proc_root: Path = Path("/proc")) -> Optional[dict]:
    if not isinstance(pid, int) or pid <= 1:
        return None
    try:
        raw = (proc_root / str(pid) / "stat").read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None
    end_comm = raw.rfind(")")
    if end_comm < 0:
        return None
    fields = raw[end_comm + 2:].split()
    if len(fields) < 20:
        return None
    try:
        return {
            "pid": pid,
            "state": fields[0],
            "ppid": int(fields[1]),
            "pgrp": int(fields[2]),
            "sid": int(fields[3]),
            "starttime": int(fields[19]),
        }
    except ValueError:
        return None


def pid_belongs_to_process_tree(
    pid: Optional[int],
    root_pid: Optional[int],
    root_starttime: Optional[int],
    pub_starttime: Optional[int] = None,
    proc_root: Path = Path("/proc"),
) -> bool:
    """Verify via /proc that `pid` is a live process inside `root_pid`'s stage session/tree."""
    if (not isinstance(pid, int) or pid <= 1
            or not isinstance(root_pid, int) or root_pid <= 1
            or not isinstance(root_starttime, int) or root_starttime <= 0):
        return False
    root_info = read_proc_stat(root_pid, proc_root=proc_root)
    if root_info is None or root_info["state"] == "Z" or root_info["starttime"] != root_starttime:
        return False
    info = read_proc_stat(pid, proc_root=proc_root)
    if info is None or info["state"] == "Z" or info["starttime"] < root_starttime:
        return False
    if type(pub_starttime) is not int or info["starttime"] != pub_starttime:
        return False
    if pid == root_pid or info["sid"] == root_pid or info["pgrp"] == root_pid:
        return True
    cur_ppid = info["ppid"]
    for _ in range(16):
        if cur_ppid == root_pid:
            return True
        if cur_ppid <= 1:
            break
        parent = read_proc_stat(cur_ppid, proc_root=proc_root)
        if parent is None or parent["starttime"] < root_starttime:
            break
        cur_ppid = parent["ppid"]
    return False


class AttributedSamples:
    """Sliding 3s rate window bound to a single (publisher_pid, starttime) identity."""

    def __init__(self, expected_node: str):
        self.expected_node = expected_node
        self.arrivals = deque(maxlen=512)
        self.seq = 0
        self.identity: Optional[Tuple[int, int]] = None

    def bind(self, identity: Optional[Tuple[int, int]]):
        if identity != self.identity:
            self.arrivals.clear()
            self.seq = 0
            self.identity = identity

    def add(self, mono_now: float, identity: Tuple[int, int]):
        if identity != self.identity:
            self.bind(identity)
        self.arrivals.append(mono_now)
        self.seq += 1

    def snapshot(self, mono_now: float, minimum_hz: float, fault: Optional[str]) -> dict:
        if self.identity is None:
            return {
                "hz": None,
                "age": None,
                "count": 0,
                "ready": False,
                "seq": 0,
                "publisher": None,
                "publisher_pid": None,
                "publisher_starttime": None,
                "first_sample_at": None,
                "last_sample_at": None,
            }
        recent = [stamp for stamp in self.arrivals if mono_now - stamp <= 3.0]
        age = max(0.0, mono_now - self.arrivals[-1]) if self.arrivals else None
        span = recent[-1] - recent[0] if len(recent) >= 2 else 0.0
        hz = (len(recent) - 1) / span if span > 0 else None
        ready = (
            fault is None
            and age is not None
            and age <= 1.0
            and len(recent) >= 3
            and span >= 0.2
            and hz is not None
            and hz >= minimum_hz
        )
        return {
            "hz": round(hz, 2) if hz is not None else None,
            "age": round(age, 3) if age is not None else None,
            "count": len(recent),
            "ready": ready,
            "seq": self.seq,
            "publisher": self.expected_node,
            "publisher_pid": self.identity[0],
            "publisher_starttime": self.identity[1],
            "first_sample_at": recent[0] if recent else None,
            "last_sample_at": self.arrivals[-1] if self.arrivals else None,
        }


class LivoProbeTracker:
    """Stateful attribution & timestamp integrity verifier for S7 FAST-LIVO2."""

    def __init__(self, publishers: Dict[str, str]):
        self.lock = Lock()
        self.publishers = publishers
        self.mapper = publishers["/fast_livo2/odometry"]
        self.fault: Optional[str] = None
        self.node_identities: Dict[str, Optional[Tuple[int, int]]] = {
            node: None for node in set(publishers.values())
        }
        self.windows: Dict[str, AttributedSamples] = {
            topic: AttributedSamples(node) for topic, node in publishers.items()
        }
        self.last_stamps: Dict[str, float] = {}
        self.tf_arrivals = deque(maxlen=128)
        self.tf_seq = 0
        self.tf_identity: Optional[Tuple[int, int]] = None

    def update_master_graph(
        self,
        pub_map: Dict[str, Iterable[str]],
        node_identities: Dict[str, Optional[Tuple[int, int]]],
    ):
        with self.lock:
            normalized_pubs = {topic: set(nodes) for topic, nodes in pub_map.items()}
            for topic, expected_node in self.publishers.items():
                foreign = normalized_pubs.get(topic, set()) - {expected_node}
                if foreign:
                    self.fault = f"{topic} 存在外部或冲突发布者：{', '.join(sorted(foreign))}"

            for node_name in list(self.node_identities):
                required_topics = [t for t, expected in self.publishers.items() if expected == node_name]
                advertising_all = all(node_name in normalized_pubs.get(t, set()) for t in required_topics)
                new_id = node_identities.get(node_name) if advertising_all else None
                if new_id != self.node_identities.get(node_name):
                    self.node_identities[node_name] = new_id
                    for topic in required_topics:
                        self.windows[topic].bind(new_id)
                        self.last_stamps.pop(topic, None)
                    if node_name == self.mapper:
                        self.tf_arrivals.clear()
                        self.tf_seq = 0
                        self.tf_identity = new_id
                        self.last_stamps.pop("/tf:aft_mapped", None)

    def _validate_stamp(self, key: str, stamp: float, ros_now: float, label: str) -> bool:
        previous = self.last_stamps.get(key)
        if not math.isfinite(stamp) or stamp <= 0 or (previous is not None and stamp < previous):
            self.fault = f"{label} 时间戳无效或回跳"
            return False
        if not -0.25 <= ros_now - stamp <= 1.0:
            self.fault = f"{label} 时间戳超出允许范围"
            return False
        if previous is not None and stamp == previous:
            return False
        self.last_stamps[key] = stamp
        return True

    def accept_topic(
        self,
        topic: str,
        caller: Optional[str],
        stamp: float,
        ros_now: float,
        mono_now: float,
    ) -> bool:
        expected_node = self.publishers[topic]
        with self.lock:
            if caller != expected_node:
                self.fault = f"{topic} 发布者归属冲突：{caller}"
                return False
            identity = self.node_identities.get(expected_node)
            if identity is None or not self._validate_stamp(topic, stamp, ros_now, topic):
                return False
            self.windows[topic].add(mono_now, identity)
            return True

    def accept_tf(
        self,
        caller: Optional[str],
        parent_frame: str,
        child_frame: str,
        stamp: float,
        static: bool,
        ros_now: float,
        mono_now: float,
    ) -> bool:
        child = child_frame.lstrip("/")
        if child != "aft_mapped":
            return False
        parent = parent_frame.lstrip("/")
        with self.lock:
            if static or caller != self.mapper or parent != "camera_init":
                self.fault = f"FAST-LIVO2 TF 归属冲突：{caller}"
                return False
            identity = self.node_identities.get(self.mapper)
            if identity is None or not self._validate_stamp("/tf:aft_mapped", stamp, ros_now, "FAST-LIVO2 TF"):
                return False
            if identity != self.tf_identity:
                self.tf_arrivals.clear()
                self.tf_seq = 0
                self.tf_identity = identity
            self.tf_arrivals.append(mono_now)
            self.tf_seq += 1
            return True

    def snapshot(self, mono_now: float) -> dict:
        with self.lock:
            topics = {
                topic: self.windows[topic].snapshot(mono_now, LIVO_MINIMUM_HZ[topic], self.fault)
                for topic in LIVO_MINIMUM_HZ
            }
            tf_ready = (
                self.fault is None
                and self.tf_identity is not None
                and bool(self.tf_arrivals)
                and (mono_now - self.tf_arrivals[-1]) <= 1.0
            )
            return {
                "topics": topics,
                "tf": tf_ready,
                "tf_seq": self.tf_seq if self.tf_identity is not None else 0,
                "tf_publisher": self.mapper if tf_ready else None,
                "tf_publisher_pid": self.tf_identity[0] if tf_ready and self.tf_identity else None,
                "tf_publisher_starttime": self.tf_identity[1] if tf_ready and self.tf_identity else None,
                "tf_sample_at": self.tf_arrivals[-1] if tf_ready else None,
                "fault": self.fault,
            }


def _resolve_master_graph(master_uri: str, caller_id: str, publishers: Dict[str, str],
                          proc_root: Path = Path("/proc")):
    with xmlrpc.client.ServerProxy(master_uri, transport=_ProbeTransport()) as master:
        code, _, state = master.getSystemState(caller_id)
        if code != 1:
            return None, None
        pubs, _, _ = state
        pub_map: Dict[str, List[str]] = {topic: list(nodes) for topic, nodes in pubs}
        identities: Dict[str, Optional[Tuple[int, int]]] = {}
        active_nodes = {node for topic in publishers for node in pub_map.get(topic, ())}
        for node_name in set(publishers.values()):
            if node_name not in active_nodes:
                identities[node_name] = None
                continue
            ncode, _, uri = master.lookupNode(caller_id, node_name)
            if ncode != 1 or not uri:
                identities[node_name] = None
                continue
            with xmlrpc.client.ServerProxy(uri, transport=_ProbeTransport()) as node_proxy:
                pcode, _, pid = node_proxy.getPid(caller_id)
            info = read_proc_stat(pid, proc_root=proc_root) if pcode == 1 and isinstance(pid, int) else None
            if info is not None and info["state"] != "Z":
                identities[node_name] = (info["pid"], info["starttime"])
            else:
                identities[node_name] = None
        return pub_map, identities


def run(run_id: str):
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, PointCloud2
    from tf2_msgs.msg import TFMessage

    rospy.init_node("s7_livo_console_probe", anonymous=True, disable_rosout=True)
    caller_id = rospy.get_name()
    master_uri = os.environ.get("ROS_MASTER_URI", "http://127.0.0.1:11311")
    publishers = livo_publishers(run_id)
    tracker = LivoProbeTracker(publishers)

    message_types = {
        "/rslidar_points": PointCloud2,
        "/imu/data": Imu,
        "/fast_livo2/odometry": Odometry,
        "/fast_livo2/cloud_registered": PointCloud2,
    }

    def receive(message, topic):
        caller = getattr(message, "_connection_header", {}).get("callerid")
        if isinstance(message, Imu):
            if not all(math.isfinite(v) for v in (
                message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z,
                message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z,
            )):
                return
        elif isinstance(message, PointCloud2):
            if not (message.width and message.height and message.data):
                return
            if topic == "/fast_livo2/cloud_registered" and message.header.frame_id.lstrip("/") != "camera_init":
                return
        elif isinstance(message, Odometry):
            if not finite_pose(message):
                return
            if (message.header.frame_id.lstrip("/") != "camera_init"
                    or message.child_frame_id.lstrip("/") != "aft_mapped"):
                return
        tracker.accept_topic(
            topic,
            caller,
            message.header.stamp.to_sec(),
            rospy.get_time(),
            time.monotonic(),
        )

    def handle_tf(message, static):
        caller = getattr(message, "_connection_header", {}).get("callerid")
        ros_now = rospy.get_time()
        mono_now = time.monotonic()
        for transform in message.transforms:
            tracker.accept_tf(
                caller,
                transform.header.frame_id,
                transform.child_frame_id,
                transform.header.stamp.to_sec(),
                static,
                ros_now,
                mono_now,
            )

    subscribers = [
        rospy.Subscriber(topic, msg_type, receive, callback_args=topic,
                         queue_size=2, buff_size=2 ** 24)
        for topic, msg_type in message_types.items()
    ]
    subscribers.extend(
        rospy.Subscriber(topic, TFMessage, handle_tf, callback_args=static, queue_size=10)
        for topic, static in (("/tf", False), ("/tf_static", True))
    )

    try:
        while not rospy.is_shutdown():
            try:
                pub_map, identities = _resolve_master_graph(master_uri, caller_id, publishers)
            except (OSError, ValueError, xmlrpc.client.Error):
                pub_map, identities = None, None
            tracker.update_master_graph(pub_map or {}, identities or {})
            print(json.dumps(dict(tracker.snapshot(time.monotonic()), run_id=run_id)), flush=True)
            time.sleep(0.20)
    finally:
        for sub in subscribers:
            sub.unregister()


if __name__ == "__main__":
    run(sys.argv[1])
