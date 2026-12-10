"""Report S2 (Cartographer 2D) and S4 (Navigation) topic and TF readiness."""
import json
import sys
import time
from threading import Lock

if __package__:
    from .ros_probe import Samples, finite_pose
else:
    from ros_probe import Samples, finite_pose


RATES = {
    "/rslidar_points": 3,
    "/odom": 10,
    "/scan": 3,
    "/amcl_pose": 0.1,
}


def run(mode, *topics):
    import rospy
    import tf2_ros
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid, Odometry
    from sensor_msgs.msg import LaserScan, PointCloud2
    try:
        from actionlib_msgs.msg import GoalStatusArray
    except ImportError:
        GoalStatusArray = None

    rospy.init_node(f"{mode}_console_probe", anonymous=True, disable_rosout=True)
    samples = {topic: Samples() for topic in topics if topic != "/map"}
    map_lock = Lock()
    map_state = {"count": 0, "last_at": None, "resolution": None, "size": None}
    nav_state = {"code": None, "text": "", "goal_id": ""}
    transforms = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(transforms)

    status_labels = {
        0: "等待执行", 1: "正在前往目标", 2: "已抢占取消", 3: "已到达目标",
        4: "规划/执行中止", 5: "目标被拒绝", 6: "正在取消", 7: "正在撤回", 8: "已撤回", 9: "丢失",
    }

    def on_nav_status(message):
        if not getattr(message, "status_list", None):
            return
        latest = message.status_list[-1]
        code = int(latest.status)
        with map_lock:
            nav_state["code"] = code
            nav_state["text"] = latest.text or status_labels.get(code, f"状态 {code}")
            nav_state["goal_id"] = getattr(latest.goal_id, "id", "")

    def on_map(message):
        info = message.info
        if not (info.width > 0 and info.height > 0 and len(message.data) == info.width * info.height):
            return
        with map_lock:
            map_state["count"] += 1
            map_state["last_at"] = time.monotonic()
            map_state["resolution"] = round(float(info.resolution), 4)
            map_state["size"] = [int(info.width), int(info.height)]

    def receive(message, topic):
        if isinstance(message, PointCloud2) and not (message.width and message.height and message.data):
            return
        if isinstance(message, LaserScan) and not message.ranges:
            return
        if isinstance(message, Odometry) and not finite_pose(message):
            return
        samples[topic].add(time.monotonic())

    type_map = {
        "/rslidar_points": PointCloud2,
        "/odom": Odometry,
        "/scan": LaserScan,
        "/amcl_pose": PoseWithCovarianceStamped,
    }
    subscribers = []
    if "/map" in topics:
        subscribers.append(rospy.Subscriber("/map", OccupancyGrid, on_map, queue_size=1, buff_size=2 ** 24))
    if mode == "s4" and GoalStatusArray is not None:
        subscribers.append(rospy.Subscriber("/move_base/status", GoalStatusArray, on_nav_status, queue_size=2))
    for topic in samples:
        subscribers.append(rospy.Subscriber(topic, type_map[topic], receive,
                                            callback_args=topic, queue_size=2, buff_size=2 ** 22))

    while not rospy.is_shutdown():
        tf_ready = False
        try:
            transform = transforms.lookup_transform("map", "base_link", rospy.Time(0))
            age = (rospy.Time.now() - transform.header.stamp).to_sec()
            tf_ready = -0.5 <= age <= 2.0
        except tf2_ros.TransformException:
            pass
        now = time.monotonic()
        topic_report = {
            topic: (
                {
                    **window.snapshot(now, RATES[topic]),
                    "ready": window.snapshot(now, RATES[topic])["count"] >= 1,
                }
                if topic == "/amcl_pose"
                else window.snapshot(now, RATES[topic])
            )
            for topic, window in samples.items()
        }
        if "/map" in topics:
            with map_lock:
                last_at = map_state["last_at"]
                count = map_state["count"]
                age = round(max(0.0, now - last_at), 3) if last_at is not None else None
                # S4 map_server publishes /map latched once; S2 publishes submap grids periodically.
                ready = (count >= 1) if mode == "s4" else (age is not None and age <= 6.0 and count >= 1)
                topic_report["/map"] = {
                    "hz": None,
                    "age": age,
                    "count": count,
                    "ready": ready,
                    "size": map_state["size"],
                }
        with map_lock:
            nav_snapshot = dict(nav_state)
        print(json.dumps({"topics": topic_report, "tf": tf_ready, "nav_status": nav_snapshot}), flush=True)
        time.sleep(0.25)

    for sub in subscribers:
        sub.unregister()
    listener.unregister()


if __name__ == "__main__":
    run(*sys.argv[1:])
