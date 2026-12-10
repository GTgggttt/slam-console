"""S0/S1 topic rates, timestamp integrity and odometry TF ownership."""
import json
import math
import sys
import time
from threading import Lock

if __package__:
    from .ros_probe import Samples, finite_pose
else:
    from ros_probe import Samples, finite_pose


PUBLISHERS = {"/imu/data": "/hipnuc_serial", "/rslidar_points": "/rslidar_sdk_node",
              "/odom": "/scout_base_node", "/odometry/filtered": "/scout_ekf",
              "/zed2i/zed_node/left/image_rect_color": "/zed2i/zed_node"}
RATES = {"/imu/data": 25, "/rslidar_points": 3, "/odom": 10, "/odometry/filtered": 5,
         "/zed2i/zed_node/left/image_rect_color": 5}
MIN_STAMP_AGE = -0.25
MAX_STAMP_AGE = 1.0


class Integrity:
    def __init__(self):
        self.stamps = {}
        self.fault = None
        self.ros_clock = None

    def accept(self, topic, stamp, now):
        previous = self.stamps.get(topic)
        if stamp <= 0 or (previous is not None and stamp < previous):
            self.fault = f"{topic} 时间戳无效或回跳"
        if not MIN_STAMP_AGE <= now - stamp <= MAX_STAMP_AGE:
            self.fault = f"{topic} 时间戳超出允许范围"
        self.stamps[topic] = stamp
        return self.fault is None and stamp != previous

    def clock(self, now, monotonic):
        previous = self.ros_clock
        self.ros_clock = now, monotonic
        if previous and abs((now - previous[0]) - (monotonic - previous[1])) > 0.2:
            self.fault = "ROS 时钟跳变"


def run(owner, *topics):
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image, Imu, PointCloud2
    from tf2_msgs.msg import TFMessage

    rospy.init_node("console_hardware_probe", disable_rosout=True)
    samples = {topic: Samples() for topic in topics}
    odometry = {}
    integrity = Integrity()
    lock = Lock()
    tf_at = None
    lidar_age_reported = False
    lidar_seen = False

    def receive(message, topic):
        nonlocal lidar_age_reported, lidar_seen
        caller = getattr(message, '_connection_header', {}).get('callerid')
        if caller != PUBLISHERS[topic]:
            with lock:
                integrity.fault = f"{topic} 发布者归属冲突：{caller}"
            return
        if isinstance(message, Imu) and not all(math.isfinite(value) for value in (
                message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z)):
            return
        if isinstance(message, Odometry) and not finite_pose(message):
            return
        if isinstance(message, (PointCloud2, Image)) and not (
                message.width and message.height and message.data):
            return
        with lock:
            stamp = message.header.stamp
            received = rospy.Time.now()
            stamp_sec, received_sec = stamp.to_sec(), received.to_sec()
            if topic == "/rslidar_points":
                first_frame = not lidar_seen
                lidar_seen = True
                if first_frame and message.header.seq == 0 and stamp.secs == 0 and stamp.nsecs == 0:
                    print(
                        f"{topic} 丢弃启动部分帧: seq=0 stamp=0.000000000 "
                        f"ros_recv={received.secs}.{received.nsecs:09d} "
                        f"monotonic_s={time.monotonic():.9f}，等待有效点云",
                        flush=True,
                    )
                    return
            accepted = integrity.accept(topic, stamp_sec, received_sec)
            if topic == "/rslidar_points" and not lidar_age_reported:
                age = received_sec - stamp_sec
                if not MIN_STAMP_AGE <= age <= MAX_STAMP_AGE:
                    lidar_age_reported = True
                    print(
                        f"{topic} 时间戳超出允许范围: seq={message.header.seq} "
                        f"stamp={stamp.secs}.{stamp.nsecs:09d} "
                        f"ros_recv={received.secs}.{received.nsecs:09d} "
                        f"age_s={age:+.9f} limits_s=[{MIN_STAMP_AGE}, {MAX_STAMP_AGE}] "
                        f"monotonic_s={time.monotonic():.9f}",
                        flush=True,
                    )
            if accepted:
                samples[topic].add(time.monotonic())
                if isinstance(message, Odometry):
                    pos = message.pose.pose.position
                    ori = message.pose.pose.orientation
                    lin = message.twist.twist.linear
                    ang = message.twist.twist.angular
                    yaw = math.degrees(math.atan2(
                        2.0 * (ori.w * ori.z + ori.x * ori.y),
                        1.0 - 2.0 * (ori.y * ori.y + ori.z * ori.z),
                    ))
                    vx = float(lin.x) if math.isfinite(lin.x) else 0.0
                    wz = float(ang.z) if math.isfinite(ang.z) else 0.0
                    odometry[topic] = {
                        "x": round(float(pos.x), 3),
                        "y": round(float(pos.y), 3),
                        "z": round(float(pos.z), 3),
                        "yaw_deg": round(yaw, 1),
                        "vx": round(vx, 3),
                        "wz": round(wz, 3),
                    }

    def odom_tf(message, static):
        nonlocal tf_at
        for transform in message.transforms:
            if transform.child_frame_id.lstrip('/') != 'base_link':
                continue
            caller = getattr(message, '_connection_header', {}).get('callerid')
            with lock:
                if static or caller != owner or transform.header.frame_id.lstrip('/') != 'odom':
                    integrity.fault = f"里程计 TF 归属冲突：{caller}"
                elif integrity.accept('/tf:odom', transform.header.stamp.to_sec(), rospy.get_time()):
                    tf_at = time.monotonic()

    types = {'/imu/data': Imu, '/rslidar_points': PointCloud2,
             '/zed2i/zed_node/left/image_rect_color': Image}
    subscribers = [rospy.Subscriber(topic, types.get(topic, Odometry), receive,
                                   callback_args=topic, queue_size=2, buff_size=2 ** 24)
                   for topic in topics]
    if owner != '-':
        subscribers.extend(rospy.Subscriber(topic, TFMessage, odom_tf, callback_args=static,
                                            queue_size=10)
                           for topic, static in (('/tf', False), ('/tf_static', True)))
    while not rospy.is_shutdown():
        with lock:
            now = time.monotonic()
            integrity.clock(rospy.get_time(), now)
            report = {"topics": {topic: window.snapshot(now, RATES[topic])
                                 for topic, window in samples.items()},
                      "odometry": dict(odometry),
                      "tf": tf_at is not None and now - tf_at < 1,
                      "fault": integrity.fault}
        print(json.dumps(report), flush=True)
        time.sleep(0.12)


if __name__ == '__main__':
    run(*sys.argv[1:])
