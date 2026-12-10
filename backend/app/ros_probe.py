"""Report S3 readiness, live odometry, trajectory, and registered point cloud preview over stdout."""

import json
import math
import os
import sys
import time
from collections import deque
from threading import Lock


MINIMUM_HZ = {
    "/rslidar_points": 3,
    "/imu/data": 25,
    "/points_fastlio": 3,
    "/Odometry": 1,
    "/cloud_registered": 1,
}


class Samples:
    def __init__(self):
        self.arrivals = deque(maxlen=512)
        self.lock = Lock()

    def add(self, timestamp):
        with self.lock:
            self.arrivals.append(timestamp)

    def snapshot(self, now, minimum_hz):
        with self.lock:
            recent = [stamp for stamp in self.arrivals if now - stamp <= 3.0]
            age = max(0.0, now - self.arrivals[-1]) if self.arrivals else None
        span = recent[-1] - recent[0] if len(recent) >= 2 else 0.0
        hz = (len(recent) - 1) / span if span else None
        return {
            "hz": round(hz, 2) if hz is not None else None,
            "age": round(age, 3) if age is not None else None,
            "count": len(recent),
            "ready": age is not None and age <= 1.0 and len(recent) >= 3
            and span >= 0.2 and hz is not None and hz >= minimum_hz,
        }


def finite_pose(message):
    pose = message.pose.pose
    return all(math.isfinite(value) for value in (
        pose.position.x, pose.position.y, pose.position.z,
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w,
    ))


def quat_to_euler_deg(qx: float, qy: float, qz: float, qw: float):
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, sinp))))

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))
    return round(roll, 1), round(pitch, 1), round(yaw, 1)


class OdometryTracker:
    """Track S3 live pose, attitude, speed, cumulative distance, and downsampled 3D trajectory."""

    def __init__(self, min_step_m: float = 0.06, max_points: int = 600):
        self.min_step_m = min_step_m
        self.max_points = max_points
        self.lock = Lock()
        self.latest = None
        self.trail = []
        self.last_trail_point = None
        self.last_pos = None
        self.last_at = None
        self.ema_speed = 0.0
        self.distance_m = 0.0
        self.count = 0

    def update(self, pos, ori, twist=None, now=None):
        now = time.monotonic() if now is None else float(now)
        x, y, z = float(pos.x), float(pos.y), float(pos.z)
        roll, pitch, yaw = quat_to_euler_deg(float(ori.x), float(ori.y), float(ori.z), float(ori.w))
        vx = vy = vz = 0.0
        has_twist = False
        if twist is not None:
            tx, ty, tz = float(twist.linear.x), float(twist.linear.y), float(twist.linear.z)
            if all(math.isfinite(v) for v in (tx, ty, tz)) and (abs(tx) + abs(ty) + abs(tz) > 1e-4):
                vx, vy, vz = tx, ty, tz
                has_twist = True
        with self.lock:
            self.count += 1
            if self.last_pos is not None and self.last_at is not None:
                dt = now - self.last_at
                dx = x - self.last_pos[0]
                dy = y - self.last_pos[1]
                dz = z - self.last_pos[2]
                step = math.sqrt(dx * dx + dy * dy + dz * dz)
                if 0.015 <= dt <= 1.5 and step < 5.0:
                    inst_speed = step / dt
                    self.ema_speed = 0.35 * inst_speed + 0.65 * self.ema_speed
                    if not has_twist:
                        vx, vy, vz = dx / dt, dy / dt, dz / dt
                elif dt > 1.5:
                    self.ema_speed = 0.0
            self.last_pos = (x, y, z)
            self.last_at = now
            speed = math.sqrt(vx * vx + vy * vy + vz * vz) if has_twist else self.ema_speed

            if self.last_trail_point is None:
                self.last_trail_point = (x, y, z)
                self.trail.append([round(x, 3), round(y, 3), round(z, 3)])
            else:
                tstep = math.sqrt(
                    (x - self.last_trail_point[0]) ** 2
                    + (y - self.last_trail_point[1]) ** 2
                    + (z - self.last_trail_point[2]) ** 2
                )
                if tstep >= self.min_step_m and tstep < 10.0:
                    self.distance_m += tstep
                    self.last_trail_point = (x, y, z)
                    self.trail.append([round(x, 3), round(y, 3), round(z, 3)])
                    if len(self.trail) > self.max_points:
                        self.trail = [self.trail[0], *self.trail[1::2]]

            self.latest = {
                "x": round(x, 3),
                "y": round(y, 3),
                "z": round(z, 3),
                "roll_deg": roll,
                "pitch_deg": pitch,
                "yaw_deg": yaw,
                "vx": round(vx, 3),
                "vy": round(vy, 3),
                "vz": round(vz, 3),
                "speed": round(speed, 3),
                "distance_m": round(self.distance_m, 3),
                "count": self.count,
            }

    def snapshot(self):
        with self.lock:
            return (
                dict(self.latest) if self.latest is not None else None,
                {
                    "points": list(self.trail),
                    "distance_m": round(self.distance_m, 3),
                    "count": self.count,
                },
            )


def extract_xyz_points(message, max_points: int = 400, max_range: float = 120.0):
    """Fast numpy extraction of float32 XYZ coordinates from a ROS PointCloud2 message."""
    import numpy as np

    step = int(getattr(message, "point_step", 0) or 0)
    raw = getattr(message, "data", b"")
    if step < 12 or not raw:
        return []
    n_total = len(raw) // step
    if n_total <= 0:
        return []

    offsets = {}
    for fld in getattr(message, "fields", ()):
        if fld.name in ("x", "y", "z") and int(getattr(fld, "datatype", 0)) == 7:
            offsets[fld.name] = int(fld.offset)
    if len(offsets) != 3:
        return []

    dtype_f32 = ">f4" if getattr(message, "is_bigendian", False) else "<f4"
    stride = max(1, n_total // max(1, max_points * 2))
    buf = np.frombuffer(raw, dtype=np.uint8, count=n_total * step).reshape((n_total, step))[::stride]

    xs = np.frombuffer(buf[:, offsets["x"]:offsets["x"] + 4].tobytes(), dtype=dtype_f32)
    ys = np.frombuffer(buf[:, offsets["y"]:offsets["y"] + 4].tobytes(), dtype=dtype_f32)
    zs = np.frombuffer(buf[:, offsets["z"]:offsets["z"] + 4].tobytes(), dtype=dtype_f32)

    valid = (
        np.isfinite(xs) & np.isfinite(ys) & np.isfinite(zs)
        & (np.abs(xs) <= max_range) & (np.abs(ys) <= max_range) & (np.abs(zs) <= max_range)
    )
    xs, ys, zs = xs[valid], ys[valid], zs[valid]
    if xs.size == 0:
        return []
    if xs.size > max_points:
        pick = np.linspace(0, xs.size - 1, max_points, dtype=np.int64)
        xs, ys, zs = xs[pick], ys[pick], zs[pick]
    return [
        [round(float(x), 2), round(float(y), 2), round(float(z), 2)]
        for x, y, z in zip(xs, ys, zs)
    ]


class CloudPreviewBuffer:
    """Bounded voxel-downsampled 3D map buffer + latest scan points for web visualization."""

    def __init__(self, voxel_size: float = 0.25, max_map_points: int = 2400, max_scan_points: int = 360):
        self.voxel_size = float(voxel_size)
        self.max_map_points = int(max_map_points)
        self.max_scan_points = int(max_scan_points)
        self.voxels = {}
        self.latest_scan = []
        self.scan_count = 0

    def ingest(self, points):
        if not points:
            return
        self.scan_count += 1
        if len(points) > self.max_scan_points:
            step = max(1, len(points) // self.max_scan_points)
            self.latest_scan = points[::step][:self.max_scan_points]
        else:
            self.latest_scan = list(points)

        inv = 1.0 / self.voxel_size
        for pt in points:
            key = (int(math.floor(pt[0] * inv)), int(math.floor(pt[1] * inv)), int(math.floor(pt[2] * inv)))
            if key not in self.voxels:
                self.voxels[key] = pt

        if len(self.voxels) > self.max_map_points:
            # Thin evenly while preserving spatial coverage and growing voxel pitch slightly.
            items = list(self.voxels.items())
            self.voxels = dict(items[::2])
            self.voxel_size = min(2.0, round(self.voxel_size * 1.25, 3))

    def to_payload(self, seq: int) -> dict:
        map_pts = list(self.voxels.values())
        return {
            "seq": int(seq),
            "map_points": map_pts,
            "scan_points": list(self.latest_scan),
            "map_count": len(map_pts),
            "scan_count": self.scan_count,
        }


def _parse_cli(argv):
    cloud_out = None
    idx = 0
    while idx < len(argv):
        if argv[idx] == "--cloud-out" and idx + 1 < len(argv):
            cloud_out = argv[idx + 1]
            idx += 2
        else:
            idx += 1
    return cloud_out


def run(cloud_out=None):
    import rospy
    import tf2_ros
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, PointCloud2

    rospy.init_node("s3_console_probe", anonymous=True, disable_rosout=True)
    samples = {topic: Samples() for topic in MINIMUM_HZ}
    message_types = {topic: PointCloud2 for topic in samples}
    message_types["/imu/data"] = Imu
    message_types["/Odometry"] = Odometry
    transforms = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(transforms)

    odom_tracker = OdometryTracker()
    cloud_buffer = CloudPreviewBuffer()
    cloud_lock = Lock()
    cloud_seq = 0
    last_cloud_write = 0.0

    def receive(message, topic):
        nonlocal cloud_seq, last_cloud_write
        now = time.monotonic()
        if isinstance(message, PointCloud2) and not (message.width and message.height and message.data):
            return
        if isinstance(message, Odometry):
            if not finite_pose(message):
                return
            odom_tracker.update(message.pose.pose.position, message.pose.pose.orientation,
                                getattr(message, "twist", None).twist if hasattr(message, "twist") else None,
                                now=now)
        elif topic == "/cloud_registered" and cloud_out and now - last_cloud_write >= 0.35:
            try:
                pts = extract_xyz_points(message, max_points=360)
                if pts:
                    with cloud_lock:
                        cloud_buffer.ingest(pts)
                        next_seq = cloud_seq + 1
                        payload = cloud_buffer.to_payload(next_seq)
                        tmp_path = f"{cloud_out}.tmp"
                        with open(tmp_path, "w", encoding="utf-8") as stream:
                            json.dump(payload, stream, separators=(",", ":"))
                        os.replace(tmp_path, cloud_out)
                        cloud_seq = next_seq
                        last_cloud_write = now
            except Exception:
                pass
        samples[topic].add(now)

    subscribers = [
        rospy.Subscriber(topic, message_type, receive, callback_args=topic,
                         queue_size=2, buff_size=2 ** 24)
        for topic, message_type in message_types.items()
    ]
    while not rospy.is_shutdown():
        tf_ready = False
        try:
            transform = transforms.lookup_transform("camera_init", "body", rospy.Time(0))
            age = (rospy.Time.now() - transform.header.stamp).to_sec()
            tf_ready = -0.25 <= age <= 1.0
        except tf2_ros.TransformException:
            pass
        now = time.monotonic()
        odom_snap, traj_snap = odom_tracker.snapshot()
        with cloud_lock:
            seq_val = cloud_seq
            map_count = len(cloud_buffer.voxels)
        report = {
            "topics": {topic: window.snapshot(now, MINIMUM_HZ[topic])
                       for topic, window in samples.items()},
            "tf": tf_ready,
            "odometry": odom_snap,
            "trajectory": traj_snap,
            "cloud_seq": seq_val,
            "cloud_points": map_count,
        }
        print(json.dumps(report), flush=True)
        time.sleep(0.25)
    for subscriber in subscribers:
        subscriber.unregister()
    listener.unregister()


if __name__ == "__main__":
    run(cloud_out=_parse_cli(sys.argv[1:]))
