"""Report S5 (ORB-SLAM3) and S6 (VINS-Fusion) topic/TF readiness, live pose/trail and tracking preview."""
import json
import math
import os
import sys
import time
from threading import Lock

if __package__:
    from .ros_probe import Samples, finite_pose
else:
    from ros_probe import Samples, finite_pose


def finite_stamped_pose(message):
    pose = message.pose
    return all(math.isfinite(value) for value in (
        pose.position.x, pose.position.y, pose.position.z,
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w,
    ))


def rate_threshold(topic: str) -> float:
    if "imu" in topic and "propagate" not in topic:
        return 25.0
    if "image" in topic:
        return 5.0
    return 1.0


def _quat_to_euler_deg(qx: float, qy: float, qz: float, qw: float):
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, sinp))))

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))
    return round(roll, 1), round(pitch, 1), round(yaw, 1)


def _encode_image_jpeg(message, max_width: int = 640):
    import cv2
    import numpy as np

    enc = (message.encoding or "").lower()
    h, w = int(message.height), int(message.width)
    if h <= 0 or w <= 0 or not message.data:
        return None
    buf = np.frombuffer(message.data, dtype=np.uint8)
    if enc in ("bgr8", "8uc3"):
        if buf.size < h * w * 3:
            return None
        img = buf[:h * w * 3].reshape((h, w, 3))
    elif enc == "rgb8":
        if buf.size < h * w * 3:
            return None
        img = cv2.cvtColor(buf[:h * w * 3].reshape((h, w, 3)), cv2.COLOR_RGB2BGR)
    elif enc in ("bgra8", "8uc4"):
        if buf.size < h * w * 4:
            return None
        img = cv2.cvtColor(buf[:h * w * 4].reshape((h, w, 4)), cv2.COLOR_BGRA2BGR)
    elif enc == "rgba8":
        if buf.size < h * w * 4:
            return None
        img = cv2.cvtColor(buf[:h * w * 4].reshape((h, w, 4)), cv2.COLOR_RGBA2BGR)
    elif enc in ("mono8", "8uc1"):
        if buf.size < h * w:
            return None
        img = buf[:h * w].reshape((h, w))
    else:
        return None

    if w > max_width:
        scale = max_width / float(w)
        img = cv2.resize(img, (max_width, max(1, int(round(h * scale)))), interpolation=cv2.INTER_AREA)
    ok, encoded = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 78])
    return encoded.tobytes() if ok else None


def _parse_cli_options(argv):
    preview_topic = None
    preview_fallback_topic = None
    preview_out = None
    track_trajectory = True
    positional = []
    idx = 0
    while idx < len(argv):
        arg = argv[idx]
        if arg == "--preview-topic" and idx + 1 < len(argv):
            preview_topic = argv[idx + 1]
            idx += 2
        elif arg == "--preview-fallback-topic" and idx + 1 < len(argv):
            preview_fallback_topic = argv[idx + 1]
            idx += 2
        elif arg == "--preview-out" and idx + 1 < len(argv):
            preview_out = argv[idx + 1]
            idx += 2
        elif arg == "--no-trajectory":
            track_trajectory = False
            idx += 1
        else:
            positional.append(arg)
            idx += 1
    return (
        positional[0],
        positional[1],
        positional[2:],
        preview_topic,
        preview_out,
        track_trajectory,
        preview_fallback_topic,
    )


def _parse_cli(argv):
    return _parse_cli_options(argv)[:6]


def _parse_argv(argv):
    return _parse_cli_options(argv)[:5]


def run(parent_frame, child_frame, *topics, preview_topic=None, preview_out=None,
        track_trajectory=True, preview_fallback_topic=None):
    import rospy
    import tf2_ros
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image, Imu

    rospy.init_node("vision_console_probe", anonymous=True, disable_rosout=True)
    samples = {topic: Samples() for topic in topics}
    transforms = tf2_ros.Buffer() if parent_frame != "-" else None
    listener = tf2_ros.TransformListener(transforms) if transforms is not None else None
    lock = Lock()
    latest_pose = None
    trail = []
    last_point = None
    distance_m = 0.0
    pose_count = 0
    preview_seq = 0
    last_preview_at = 0.0
    last_primary_preview_at = 0.0

    def msg_type(topic: str):
        if "image" in topic:
            return Image
        if topic.endswith("/imu") or topic.endswith("/imu/data"):
            return Imu
        if topic.endswith("/camera_pose"):
            return PoseStamped
        return Odometry

    def record_pose(pos, ori):
        nonlocal latest_pose, last_point, distance_m, pose_count, trail
        x, y, z = float(pos.x), float(pos.y), float(pos.z)
        roll, pitch, yaw = _quat_to_euler_deg(float(ori.x), float(ori.y), float(ori.z), float(ori.w))
        with lock:
            pose_count += 1
            latest_pose = {
                "x": round(x, 3),
                "y": round(y, 3),
                "z": round(z, 3),
                "roll_deg": roll,
                "pitch_deg": pitch,
                "yaw_deg": yaw,
            }
            if last_point is None:
                last_point = (x, y, z)
                trail.append([round(x, 3), round(y, 3), round(z, 3)])
            else:
                step = math.sqrt((x - last_point[0]) ** 2 + (y - last_point[1]) ** 2 + (z - last_point[2]) ** 2)
                if step >= 0.025:
                    distance_m += step
                    last_point = (x, y, z)
                    trail.append([round(x, 3), round(y, 3), round(z, 3)])
                    if len(trail) > 800:
                        # Thin older points while preserving the start and latest tail.
                        trail = [trail[0], *trail[1::2]]

    def receive(message, topic):
        if isinstance(message, Image) and not (message.width and message.height and message.data):
            return
        if isinstance(message, Imu) and not all(math.isfinite(v) for v in (
                message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z)):
            return
        if isinstance(message, Odometry):
            if not finite_pose(message):
                return
            if track_trajectory and "odometry" in topic:
                record_pose(message.pose.pose.position, message.pose.pose.orientation)
        if isinstance(message, PoseStamped):
            if not finite_stamped_pose(message):
                return
            if track_trajectory and latest_pose is None:
                record_pose(message.pose.position, message.pose.orientation)
        samples[topic].add(time.monotonic())

    def receive_preview(message, is_primary=True):
        nonlocal preview_seq, last_preview_at, last_primary_preview_at
        now = time.monotonic()
        if not is_primary and last_primary_preview_at > 0.0 and now - last_primary_preview_at < 2.5:
            return
        if now - last_preview_at < 0.18:
            return
        try:
            jpeg = _encode_image_jpeg(message)
            if not jpeg:
                return
            tmp_path = f"{preview_out}.tmp"
            with open(tmp_path, "wb") as stream:
                stream.write(jpeg)
            os.replace(tmp_path, preview_out)
            with lock:
                last_preview_at = now
                if is_primary:
                    last_primary_preview_at = now
                preview_seq += 1
        except Exception:
            pass

    subscribers = [
        rospy.Subscriber(topic, msg_type(topic), receive, callback_args=topic,
                         queue_size=2, buff_size=2 ** 23)
        for topic in topics
    ]
    if preview_topic and preview_out:
        subscribers.append(
            rospy.Subscriber(preview_topic, Image, receive_preview, callback_args=True,
                             queue_size=1, buff_size=2 ** 23)
        )
        if preview_fallback_topic and preview_fallback_topic != preview_topic:
            subscribers.append(
                rospy.Subscriber(preview_fallback_topic, Image, receive_preview, callback_args=False,
                                 queue_size=1, buff_size=2 ** 23)
            )

    while not rospy.is_shutdown():
        tf_ready = False
        if transforms is not None:
            try:
                transform = transforms.lookup_transform(parent_frame, child_frame, rospy.Time(0))
                age = (rospy.Time.now() - transform.header.stamp).to_sec()
                tf_ready = -0.5 <= age <= 2.0
            except tf2_ros.TransformException:
                pass
        now = time.monotonic()
        with lock:
            report = {
                "topics": {topic: window.snapshot(now, rate_threshold(topic))
                           for topic, window in samples.items()},
                "tf": tf_ready,
                "pose": dict(latest_pose) if latest_pose is not None else None,
                "trajectory": {
                    "points": list(trail),
                    "distance_m": round(distance_m, 3),
                    "count": pose_count,
                },
                "preview_seq": preview_seq,
            }
        print(json.dumps(report), flush=True)
        time.sleep(0.25)

    for sub in subscribers:
        sub.unregister()
    if listener is not None:
        listener.unregister()


if __name__ == "__main__":
    p_frame, c_frame, topic_list, p_topic, p_out, track_traj, p_fallback = _parse_cli_options(sys.argv[1:])
    run(
        p_frame,
        c_frame,
        *topic_list,
        preview_topic=p_topic,
        preview_out=p_out,
        track_trajectory=track_traj,
        preview_fallback_topic=p_fallback,
    )
