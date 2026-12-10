import io
import json
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import patch

from app import hardware_probe
from app.hardware import HardwareSession


class Stamp:
    def __init__(self, value):
        self.secs, self.nsecs = divmod(round(value * 1_000_000_000), 1_000_000_000)

    def to_sec(self):
        return self.secs + self.nsecs / 1_000_000_000


class Cloud:
    def __init__(self, stamp, seq=0, caller='/rslidar_sdk_node'):
        self.header = SimpleNamespace(stamp=Stamp(stamp), seq=seq)
        self._connection_header = {'callerid': caller}
        self.width, self.height, self.data = 1, 1, b'point'


class HardwareProbeTest(unittest.TestCase):
    def observe(self, events):
        callbacks = {}
        clock = {'ros': 1000.0, 'mono': 10.0}
        events = iter(events)

        def subscribe(topic, kind, callback, callback_args, **kwargs):
            callbacks[topic] = lambda message: callback(message, callback_args)
            return SimpleNamespace()

        def shutdown():
            event = next(events, None)
            if event is None:
                return True
            elapsed, message, offset = (*event, 0.0) if len(event) == 2 else event
            clock.update(ros=1000.0 + elapsed + offset, mono=10.0 + elapsed)
            if message is not None:
                callbacks['/rslidar_points'](message)
            return False

        modules = {}
        for name in ('rospy', 'nav_msgs', 'nav_msgs.msg', 'sensor_msgs',
                     'sensor_msgs.msg', 'tf2_msgs', 'tf2_msgs.msg'):
            modules[name] = ModuleType(name)
        modules['rospy'].init_node = lambda *args, **kwargs: None
        modules['rospy'].Subscriber = subscribe
        modules['rospy'].Time = SimpleNamespace(now=lambda: Stamp(clock['ros']))
        modules['rospy'].get_time = lambda: clock['ros']
        modules['rospy'].is_shutdown = shutdown
        modules['nav_msgs.msg'].Odometry = type('Odometry', (), {})
        modules['sensor_msgs.msg'].Imu = type('Imu', (), {})
        modules['sensor_msgs.msg'].Image = type('Image', (), {})
        modules['sensor_msgs.msg'].PointCloud2 = Cloud
        modules['tf2_msgs.msg'].TFMessage = type('TFMessage', (), {})
        output = io.StringIO()
        with patch.dict('sys.modules', modules), patch.object(
                hardware_probe.time, 'monotonic', side_effect=lambda: clock['mono']), patch.object(
                hardware_probe.time, 'sleep'), redirect_stdout(output):
            hardware_probe.run('-', '/rslidar_points')
        lines = output.getvalue().splitlines()
        return [json.loads(line) for line in lines if line.startswith('{')], [
            line for line in lines if not line.startswith('{')]

    def healthy(self):
        return [(index * 0.12, Cloud(1000.0 + index * 0.12 - 0.05, index))
                for index in range(1, 4)]

    def test_startup_partial_frame_is_dropped_and_fresh_stream_is_required(self):
        reports, diagnostics = self.observe([(0, Cloud(0)), *self.healthy()])
        self.assertTrue(all(report['fault'] is None for report in reports))
        self.assertEqual(reports[0]['topics']['/rslidar_points']['count'], 0)
        self.assertTrue(all(not report['topics']['/rslidar_points']['ready'] for report in reports[:3]))
        self.assertTrue(reports[-1]['topics']['/rslidar_points']['ready'])
        self.assertEqual(len(diagnostics), 1)
        self.assertIn('丢弃启动部分帧', diagnostics[0])
        self.assertIn('stamp=0.000000000', diagnostics[0])

    def test_one_partial_frame_then_silence_never_becomes_ready_and_times_out(self):
        reports, _ = self.observe([(0, Cloud(0)), (1.0, None), (16.0, None)])
        self.assertTrue(all(report['fault'] is None for report in reports))
        self.assertTrue(all(report['topics']['/rslidar_points']['count'] == 0 for report in reports))
        self.assertTrue(all(not report['topics']['/rslidar_points']['ready'] for report in reports))
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        session = HardwareSession(SimpleNamespace(workspace=Path(directory.name)), {})
        session.profile.startup_timeout = 0.01
        with self.assertRaisesRegex(RuntimeError, '就绪超时'):
            session._wait_for(lambda: reports[-1]['topics']['/rslidar_points']['ready'], '雷达点云')

    def test_second_zero_stamp_latches_failure_even_if_sequence_is_zero(self):
        reports, diagnostics = self.observe([(0, Cloud(0)), (0.12, Cloud(0)), *self.healthy()[1:]])
        self.assertIn('时间戳', reports[1]['fault'])
        self.assertIsNotNone(reports[-1]['fault'])
        self.assertEqual(sum('丢弃启动部分帧' in line for line in diagnostics), 1)

    def test_zero_stamp_after_a_valid_frame_is_a_fault(self):
        reports, diagnostics = self.observe([(0, Cloud(999.95, 0)), (0.12, Cloud(0)),
                                              *self.healthy()[1:]])
        self.assertIn('时间戳', reports[1]['fault'])
        self.assertIsNotNone(reports[-1]['fault'])
        self.assertFalse(any('丢弃启动部分帧' in line for line in diagnostics))

    def test_zero_stamp_with_a_different_sequence_and_negative_stamp_are_faults(self):
        for message in (Cloud(0, 1), Cloud(-1, 0)):
            with self.subTest(stamp=message.header.stamp.to_sec(), seq=message.header.seq):
                reports, diagnostics = self.observe([(0, message)])
                self.assertIn('时间戳', reports[0]['fault'])
                self.assertFalse(any('丢弃启动部分帧' in line for line in diagnostics))

    def test_publisher_conflict_is_not_cleared_by_partial_or_valid_frames(self):
        reports, _ = self.observe([(0, Cloud(0, caller='/foreign')), (0.12, Cloud(0)),
                                    *self.healthy()[1:]])
        self.assertTrue(all('归属冲突' in report['fault'] for report in reports))
        self.assertFalse(reports[-1]['topics']['/rslidar_points']['ready'])

    def test_old_and_future_first_frames_still_fail_with_original_limits(self):
        for stamp in (998.99, 1000.26):
            with self.subTest(stamp=stamp):
                reports, _ = self.observe([(0, Cloud(stamp))])
                self.assertIn('超出允许范围', reports[0]['fault'])
        self.assertEqual((hardware_probe.MIN_STAMP_AGE, hardware_probe.MAX_STAMP_AGE), (-0.25, 1.0))

    def test_window_boundaries_are_unchanged(self):
        for age in (-0.25, 1.0):
            with self.subTest(age=age):
                reports, _ = self.observe([(0, Cloud(1000.0 - age))])
                self.assertIsNone(reports[0]['fault'])

    def test_wall_clock_jump_still_latches_fault(self):
        reports, _ = self.observe([(0, Cloud(0)), (0.12, Cloud(1000.77, 1), 0.7)])
        self.assertEqual(reports[-1]['fault'], 'ROS 时钟跳变')

    def test_stream_regression_and_stale_stream_remain_failures(self):
        reports, _ = self.observe([*self.healthy(), (0.48, Cloud(1000.1, 4))])
        self.assertIn('回跳', reports[-1]['fault'])
        reports, _ = self.observe([*self.healthy(), (2.0, None)])
        self.assertFalse(reports[-1]['topics']['/rslidar_points']['ready'])
