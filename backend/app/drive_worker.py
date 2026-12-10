"""Separate ROS process. The current Scout integration permits zero output only."""
import json
import math
import os
import socket
import sys
import time
from threading import Event, Thread

if __package__:
    from .can_feedback import CanFeedback
    from .drive_safety import DriveSafety
else:
    from can_feedback import CanFeedback
    from drive_safety import DriveSafety


def exclusive_output(state, topic, driver, owner, nav_topic="", nav_publisher="/move_base"):
    pubs, subs, _ = state
    pub_map = dict(pubs)
    sub_map = dict(subs)
    base_ok = (pub_map.get(topic) == [owner] and not pub_map.get('/cmd_vel')
               and set(sub_map.get(topic, [])) <= {driver})
    if not base_ok or not nav_topic:
        return base_ok
    return (set(pub_map.get(nav_topic, [])) <= {nav_publisher}
            and set(sub_map.get(nav_topic, [])) <= {owner})


HARD_MAX_LINEAR = 0.50
HARD_MAX_ANGULAR = 1.00


def main(path, topic, driver, parent, nav_topic="", _reserved_nav_gate="0",
         max_linear="0.2", max_angular="0.4", manual_motion_gate="0"):
    import rospy
    from geometry_msgs.msg import Twist
    from xmlrpc.client import ServerProxy, Transport
    try:
        from actionlib_msgs.msg import GoalID
    except ImportError:
        GoalID = None

    class BoundedTransport(Transport):
        def make_connection(self, host):
            connection = super().make_connection(host)
            connection.timeout = 0.12
            return connection

    # Fail-closed by default: non-zero manual teleop requires BOTH explicit session arming
    # (manual_motion_gate="1") AND host CONSOLE_SCOUT_STATIC_WINDOW=1 + CONSOLE_SCOUT_MOTION_WINDOW=1,
    # enforced through DriveSafety's 250 ms monotonic deadman watchdog, rotating challenge, and hard speed clamps.
    # Autonomous navigation non-zero output remains disabled until downstream <=300 ms fallback is verified.
    allow_manual = (
        str(manual_motion_gate) == "1"
        and os.environ.get("CONSOLE_SCOUT_STATIC_WINDOW") == "1"
        and os.environ.get("CONSOLE_SCOUT_MOTION_WINDOW") == "1"
    )
    raw_linear = float(max_linear)
    raw_angular = float(max_angular)
    if not (math.isfinite(raw_linear) and math.isfinite(raw_angular)):
        raise ValueError("速度上限必须为有限数值")
    clamped_linear = min(HARD_MAX_LINEAR, max(0.05, raw_linear))
    clamped_angular = min(HARD_MAX_ANGULAR, max(0.10, raw_angular))
    rospy.init_node("console_drive", disable_rosout=True)
    output = rospy.Publisher(topic, Twist, queue_size=1, tcp_nodelay=True)
    cancel_pub = (rospy.Publisher("/move_base/cancel", GoalID, queue_size=1)
                  if nav_topic and GoalID is not None else None)
    safety = DriveSafety(motion_allowed=allow_manual, nav_allowed=False,
                         max_linear=clamped_linear, max_angular=clamped_angular)
    nav_sub = None
    if nav_topic and hasattr(rospy, "Subscriber"):
        nav_sub = rospy.Subscriber(
            nav_topic, Twist,
            lambda msg: safety.nav_input(msg.linear.x, msg.angular.z),
            queue_size=1,
        )
    graph = (0.0, False)
    stop = Event()

    def inspect_graph():
        nonlocal graph
        while not stop.is_set():
            try:
                with ServerProxy(os.environ["ROS_MASTER_URI"], transport=BoundedTransport()) as master:
                    code, _, state = master.getSystemState(rospy.get_name())
                valid = code == 1 and exclusive_output(state, topic, driver, rospy.get_name(), nav_topic)
            except Exception:
                valid = False
            graph = (time.monotonic(), valid)
            stop.wait(0.04)

    Thread(target=inspect_graph, daemon=True).start()
    feedback = CanFeedback()
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as control:
            control.bind(path)
            os.chmod(path, 0o600)
            control.setblocking(False)
            reported = None
            last_report = 0.0
            reported_diagnostic = None
            while not rospy.is_shutdown() and os.getppid() == int(parent):
                now = time.monotonic()
                protocol = feedback.sample(now)
                diagnostic = getattr(feedback, "diagnostic", None) if protocol is None else None
                runtime_validated = getattr(feedback, 'runtime_validated', False)
                if not runtime_validated:
                    diagnostic = getattr(feedback, 'validation_error', None) or diagnostic
                if diagnostic and diagnostic != reported_diagnostic:
                    print(diagnostic, file=sys.stderr, flush=True)
                reported_diagnostic = diagnostic
                graph_at, graph_ok = graph
                healthy = bool(protocol and runtime_validated
                               and graph_ok and now - graph_at < 0.20)
                safety.health(healthy)
                try:
                    packet, address = control.recvfrom(2048)
                except BlockingIOError:
                    packet = None
                if packet:
                    try:
                        request = json.loads(packet)
                        operation = request.pop("action")
                        result = safety.command(operation, **request)
                        if operation in ("estop", "cancel_nav") and cancel_pub is not None:
                            cancel_pub.publish(GoalID())
                    except (ValueError, TypeError, KeyError) as error:
                        result = {"error": str(error)}
                message = Twist()
                cmd_linear, cmd_angular = safety.output()
                message.linear.x, message.angular.z = cmd_linear, cmd_angular
                output.publish(message)
                if packet:
                    try:
                        control.sendto(json.dumps(result).encode(), address)
                    except OSError:
                        pass
                summary = {"ready": healthy, "protocol": protocol, "graph_ok": graph_ok,
                           "estopped": safety.estopped, "motion_allowed": allow_manual,
                           "nav_allowed": False,
                           "driver_connected": output.get_num_connections() == 1,
                           "lease_active": bool(safety.lease),
                           "linear_cmd": round(float(cmd_linear), 4),
                           "angular_cmd": round(float(cmd_angular), 4),
                           "max_linear": round(float(safety.max_linear), 3),
                           "max_angular": round(float(safety.max_angular), 3)}
                if summary != reported or now - last_report >= 0.10:
                    print(json.dumps(summary), flush=True)
                    last_report, reported = now, summary
                stop.wait(0.010)
    finally:
        stop.set()
        if nav_sub is not None and hasattr(nav_sub, "unregister"):
            nav_sub.unregister()
        feedback.close()
        if not rospy.is_shutdown():
            if cancel_pub is not None:
                cancel_pub.publish(GoalID())
            output.publish(Twist())
            time.sleep(0.04)


if __name__ == "__main__":
    main(*sys.argv[1:])
