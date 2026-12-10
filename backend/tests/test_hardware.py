import fcntl
import json
import socket
import struct
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch
from xml.etree import ElementTree as ET

import yaml
from fastapi.testclient import TestClient

from app.can_feedback import CanFeedback, FRAME, feedback_id
from app.config import CONSOLE
from app.drive_safety import DriveSafety, ZERO
from app.drive_worker import exclusive_output
from app.hardware import (SAFETY_DEBOUNCE, HardwareRuntime, HardwareSession, HardwareSettings,
                          write_configs)
from app.hardware_probe import Integrity
from app.main import create_app


class FrameQueue:
    def __init__(self):
        self.frames = []

    def push(self, *identifiers, flags=0):
        for identifier in identifiers:
            checksum = ((identifier & 0xff) + (identifier >> 8) + 8) & 0xff
            payload = bytes(7) + bytes([checksum])
            self.frames.append((FRAME.pack(identifier, 8, payload), None, flags, None))

    def push_raw(self, identifier, payload, *, length=8, flags=0):
        frame = FRAME.pack(identifier, length, bytes.fromhex(payload))
        self.frames.append((frame, None, flags, None))

    def recvmsg(self, size):
        if not self.frames:
            raise BlockingIOError
        return self.frames.pop(0)


class FeedbackTest(unittest.TestCase):
    def test_socket_filters_receive_standard_feedback_not_error_or_extended_frames(self):
        with patch('app.can_feedback.socket.socket') as factory:
            feedback = CanFeedback()
            try:
                channel = factory.return_value
                channel.bind.assert_called_once_with(('can0',))
                arguments = channel.setsockopt.call_args.args
                self.assertEqual(arguments[:2], (socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER))
                filters = list(struct.iter_unpack('=II', arguments[2]))
                self.assertEqual({identifier for identifier, _ in filters}, {0x151, 0x131, 0x211, 0x221, 0x241})
                for identifier, mask in filters:
                    self.assertFalse(mask & socket.CAN_ERR_FLAG)
                    self.assertTrue(mask & socket.CAN_EFF_FLAG)
                    self.assertTrue(mask & socket.CAN_RTR_FLAG)
                    for frame_id, expected in ((identifier, True), (identifier + 1, False),
                                               (identifier | socket.CAN_EFF_FLAG, False),
                                               (identifier | socket.CAN_RTR_FLAG, False)):
                        self.assertEqual((frame_id & mask) == (identifier & mask), expected)
            finally:
                feedback.close()
            channel.close.assert_called_once()

    def setUp(self):
        self.feedback = CanFeedback.__new__(CanFeedback)
        self.feedback.socket = FrameQueue()
        self.feedback.arrivals = {}
        self.feedback.polled = None
        self.feedback.sample(1)

    def test_v1_value_set_response_does_not_make_fresh_v1_mixed(self):
        queue = self.feedback.socket
        queue.push(0x151, 0x131)
        self.assertEqual(self.feedback.sample(1.02), 'v1')
        queue.push_raw(0x211, 'aa 00 00 00 00 00 00 c5')
        self.assertEqual(self.feedback.sample(1.04), 'v1')
        queue.push_raw(0x211, '00 00 00 00 00 00 00 1b')
        queue.push_raw(0x211, '00 00 00 00 00 00 01 1c')
        self.assertEqual(self.feedback.sample(1.06), 'v1')

    def test_shared_id_alone_is_unknown_and_v2_needs_fresh_system_feedback(self):
        queue = self.feedback.socket
        queue.push_raw(0x211, '00 01 e4 00 00 00 00 15')
        self.assertIsNone(self.feedback.sample(1.02))
        queue.push(0x221)
        self.assertEqual(self.feedback.sample(1.04), 'v2')
        for now in (1.10, 1.20, 1.26):
            queue.push(0x221, 0x241)
            queue.push_raw(0x211, 'aa 00 00 00 00 00 00 c5')
            queue.push_raw(0x211, '00 00 00 00 00 00 00 1b')
            queue.push_raw(0x211, '03 01 58 02 00 00 00 15')
            queue.push_raw(0x211, '00 04 58 02 00 00 00 15')
            queue.push_raw(0x211, '00 01 e4 00 00 00 00 15', length=7)
            queue.push_raw(0x211, '00 01 e4 00 00 00 00 15', flags=socket.MSG_DONTROUTE)
            queue.push_raw(0x211, '00 00 00 00 00 00 01 1c')
            queue.push_raw(0x211, '00 01 58 02 00 00 00 27')
            queue.push_raw(0x211, '00 01 e4 00 00 00 00 00')
            protocol = self.feedback.sample(now)
            if now < 1.26:
                self.assertEqual(protocol, 'v2')
                self.assertIsNone(self.feedback.diagnostic)
        self.assertIsNone(protocol)
        self.assertIn('0x211', self.feedback.diagnostic)
        self.assertEqual(self.feedback.arrivals[0x211], 1)
        queue.push_raw(0x211, '02 03 e0 00 00 00 00 16')
        self.assertEqual(self.feedback.sample(1.28), 'v2')
        queue.push(0x151, 0x131)
        self.assertIsNone(self.feedback.sample(1.30))

    def test_shared_replies_cannot_create_v2_system_evidence(self):
        queue = self.feedback.socket
        for counter in (0, 1, 10, 64, 229, 255):
            with self.subTest(counter=counter):
                reply = bytes(6) + bytes([counter, (0x1b + counter) & 0xff])
                self.assertIsNone(feedback_id(FRAME.pack(0x211, 8, reply), 0))
                queue.push_raw(0x211, reply.hex())
        queue.push_raw(0x211, '00 01 58 02 00 00 00 27')
        queue.push(0x221)
        self.assertIsNone(self.feedback.sample(1.02))
        self.assertNotIn(0x211, self.feedback.arrivals)
        self.assertIn('0x211', self.feedback.diagnostic)
        self.assertIsNone(self.feedback.sample(1.25))
        self.assertIsNone(self.feedback.diagnostic)

    def test_both_required_classes_have_independent_monotonic_expiry(self):
        self.feedback.socket.push(0x221)
        self.feedback.socket.push_raw(0x211, '00 01 e4 00 00 00 00 15')
        self.assertEqual(self.feedback.sample(1.02), 'v2')
        for now in (1.1, 1.2, 1.25):
            self.feedback.socket.push(0x241, 0x231)
            self.feedback.socket.push_raw(0x211, '00 01 e4 00 00 00 00 16')
            protocol = self.feedback.sample(now)
        self.assertIsNone(protocol)

    def test_v1_and_reject_echo_rtr_bad_checksum_and_mixed_feedback(self):
        queue = self.feedback.socket
        queue.push(0x151, 0x131, flags=socket.MSG_DONTROUTE)
        queue.push(0x40000151, 0x20000131)
        queue.push(0x151, 0x131, flags=socket.MSG_TRUNC)
        queue.push_raw(0x131, '00 00 00 00 00 00 00 3a', length=2)
        queue.frames.append((FRAME.pack(0x151, 8, bytes(8)), None, 0, None))
        self.assertIsNone(self.feedback.sample(1.02))
        queue.push(0x151, 0x131)
        self.assertEqual(self.feedback.sample(1.03), 'v1')
        queue.push(0x221)
        self.assertIsNone(self.feedback.sample(1.04))
        queue.push(0x151, 0x131)
        self.assertIsNone(self.feedback.sample(1.40), 'queued frames after a gap cannot re-arm')


class SafetyTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.safety = DriveSafety(True, lambda: self.now)
        self.safety.health(True)

    def drive(self):
        lease = self.safety.command('acquire')
        self.safety.command('drive', **lease, deadman=True, linear=1.0)
        self.assertEqual(self.safety.output(), (0.15, 0))
        return lease

    def test_lease_watchdog_replay_and_wall_clock_jump(self):
        lease = self.drive()
        with self.assertRaises(ValueError):
            self.safety.command('acquire')
        with self.assertRaises(ValueError):
            self.safety.command('drive', **lease, deadman=True, linear=1.0)
        with patch('time.time', return_value=-1e6):
            self.now += 0.24
            self.assertNotEqual(self.safety.output(), ZERO)
            self.now += 0.025
            self.assertEqual(self.safety.output(), ZERO)
        self.safety.command('acquire')

    def test_estop_reset_deadman_and_feedback_loss(self):
        lease = self.drive()
        self.safety.command('estop')
        self.assertEqual(self.safety.output(), ZERO)
        with self.assertRaises(ValueError):
            self.safety.command('acquire')
        self.safety.health(False)
        with self.assertRaises(ValueError):
            self.safety.command('reset')
        self.safety.health(True)
        self.safety.command('reset')
        with self.assertRaises(ValueError):
            self.safety.command('drive', **lease, deadman=True)
        self.safety.command('release', lease=self.drive()['lease'])
        self.assertEqual(self.safety.output(), ZERO)
        self.safety.command('drive', lease=self.drive()['lease'], deadman=False)
        self.assertEqual(self.safety.output(), ZERO)
        self.drive()
        self.safety.health(False)
        self.assertEqual(self.safety.output(), ZERO)

    def test_production_mode_cannot_acquire(self):
        guard = DriveSafety(False)
        guard.health(True)
        with self.assertRaises(ValueError):
            guard.command('acquire')
        self.assertEqual(guard.output(), ZERO)

    def test_velocity_graph_rejects_foreign_publishers_and_subscribers(self):
        topic, driver, worker = '/private/final', '/scout_base_node', '/console_drive'
        valid = [[[topic, [worker]]], [[topic, [driver]]], []]
        self.assertTrue(exclusive_output(valid, topic, driver, worker))
        valid[0].append(['/cmd_vel', ['/unknown']])
        self.assertFalse(exclusive_output(valid, topic, driver, worker))
        valid[0].pop()
        valid[0][0][1].append('/unknown')
        self.assertFalse(exclusive_output(valid, topic, driver, worker))
        valid[0][0][1].pop()
        valid[1][0][1].append('/unknown')
        self.assertFalse(exclusive_output(valid, topic, driver, worker))


class ReadOnlyV2InspectionTest(unittest.TestCase):
    frames = {0x211: '00 00 00 f8 00 00 00 00', 0x221: '00 00 00 00 00 00 00 00',
              0x241: 'aa 00 00 00 00 00 00 f6'}

    def feedback(self, profile='scout-mini-v2'):
        feedback = CanFeedback.__new__(CanFeedback)
        feedback.profile = profile
        feedback.socket = FrameQueue()
        feedback.arrivals = {}
        feedback.polled = None
        feedback.sample(1)
        return feedback

    def push(self, feedback, identifiers=(0x211, 0x221, 0x241), flags=0):
        for identifier in identifiers:
            feedback.socket.push_raw(identifier, self.frames[identifier], flags=flags)

    def test_real_capture_matches_selected_format_but_auto_remains_strict(self):
        for profile, expected in (('auto', None), ('scout-mini-v2', 'v2')):
            with self.subTest(profile=profile):
                feedback = self.feedback(profile)
                self.push(feedback)
                self.assertEqual(feedback.sample(1.02), expected)
                if profile == 'auto':
                    self.assertIn('0x211', feedback.diagnostic)
                else:
                    self.assertIsNone(feedback.diagnostic)

    def test_all_three_feedback_classes_expire_independently(self):
        for missing in self.frames:
            with self.subTest(missing=missing):
                feedback = self.feedback()
                self.push(feedback)
                self.assertEqual(feedback.sample(1.02), 'v2')
                for now in (1.10, 1.20, 1.26):
                    self.push(feedback, tuple(identifier for identifier in self.frames if identifier != missing))
                    observed = feedback.sample(now)
                self.assertIsNone(observed)
                self.assertEqual(feedback.arrivals[missing], 1)
                self.assertIn(hex(missing), feedback.diagnostic)

    def test_shared_replies_bad_fields_and_echo_cannot_refresh_system(self):
        feedback = self.feedback()
        self.push(feedback)
        self.assertEqual(feedback.sample(1.02), 'v2')
        for now in (1.10, 1.20, 1.26):
            self.push(feedback, (0x221, 0x241))
            for payload in ('aa 00 00 00 00 00 00 c5', '00 00 00 00 00 00 01 1c',
                            '00 01 e4 00 00 00 00 00', '00 00 00 f8 01 00 00 00',
                            '00 00 00 f8 00 00 01 00', '00 00 00 f8 00 80 00 00',
                            '01 00 00 f8 00 00 00 00'):
                feedback.socket.push_raw(0x211, payload)
            for flags in (socket.MSG_DONTROUTE, socket.MSG_TRUNC):
                self.push(feedback, (0x211,), flags)
            feedback.socket.push_raw(0x211, self.frames[0x211], length=7)
            observed = feedback.sample(now)
        self.assertIsNone(observed)
        self.assertEqual(feedback.arrivals[0x211], 1)

    def test_mixed_protocol_and_missing_rc_do_not_pass(self):
        feedback = self.feedback()
        self.push(feedback, (0x211, 0x221))
        self.assertIsNone(feedback.sample(1.02))
        self.assertIn('0x241', feedback.diagnostic)
        self.push(feedback, (0x241,))
        self.assertEqual(feedback.sample(1.04), 'v2')
        feedback.socket.push(0x151, 0x131)
        self.assertIsNone(feedback.sample(1.06))
        self.assertIn('混合协议', feedback.diagnostic)

    def test_invalid_motion_rc_extended_error_and_rtr_are_rejected(self):
        for identifier, payload in ((0x221, '00 00 00 00 00 00 00 01'),
                                    (0x241, 'aa 65 00 00 00 00 00 00'),
                                    (0x241, 'aa 00 00 00 00 00 01 00')):
            with self.subTest(identifier=identifier, payload=payload):
                feedback = self.feedback()
                self.push(feedback, tuple(value for value in self.frames if value != identifier))
                feedback.socket.push_raw(identifier, payload)
                self.assertIsNone(feedback.sample(1.02))
        for flag in (socket.CAN_EFF_FLAG, socket.CAN_ERR_FLAG, socket.CAN_RTR_FLAG):
            with self.subTest(flag=flag):
                feedback = self.feedback()
                self.push(feedback, (0x221, 0x241))
                feedback.socket.push_raw(0x211 | flag, self.frames[0x211])
                self.assertIsNone(feedback.sample(1.02))

    def test_profile_is_explicit_and_invalid_profile_does_not_open_socket(self):
        with self.assertRaises(ValueError):
            HardwareSettings(can_inspection_profile='scout-mini-v2')
        with patch.dict('os.environ', {'CONSOLE_CAN_INSPECTION_PROFILE': 'scout-mini-v2'}), patch(
                'app.can_feedback.socket.socket') as factory:
            feedback = CanFeedback()
            self.assertEqual(feedback.profile, 'auto')
            feedback.close()
            factory.reset_mock()
            with self.assertRaisesRegex(ValueError, '未知'):
                CanFeedback(profile='force-all')
            factory.assert_not_called()

    def test_128_ambiguous_frames_preserve_existing_readonly_evidence(self):
        feedback = self.feedback()
        self.push(feedback)
        self.assertEqual(feedback.sample(1.02), 'v2')
        for _ in range(128):
            feedback.socket.push_raw(0x211, '00 00 00 00 00 00 01 1c')
        self.assertEqual(feedback.sample(1.04), 'v2')
        self.assertTrue(all(feedback.arrivals[identifier] == 1 for identifier in self.frames))
        for _ in range(129):
            feedback.socket.push_raw(0x211, '00 00 00 00 00 00 01 1c')
        self.assertIsNone(feedback.sample(1.06))

    def test_runtime_override_is_limited_to_s0_can_only(self):
        with tempfile.TemporaryDirectory() as directory, patch.dict('os.environ', {
                'CONSOLE_CAN_INSPECTION_PROFILE': 'scout-mini-v2'}):
            runtime = HardwareRuntime(Path(directory))
            with patch('app.hardware.check_interface'), patch('app.hardware.CanFeedback') as factory, patch.object(
                    runtime, 'master_online', return_value=False):
                factory.return_value.sample.return_value = 'v2'
                passed, detail = runtime.preflight(HardwareSettings(modules=['can']))
                self.assertTrue(passed, detail)
                self.assertIn('只收点检', detail)
                self.assertIn('不构成', detail)
                factory.assert_called_once_with(profile='scout-mini-v2')
                factory.return_value.close.assert_called_once()
            for settings in (HardwareSettings(scenario='s1'), HardwareSettings(modules=['scout']),
                             HardwareSettings(modules=['can', 'imu'])):
                with self.subTest(settings=settings), patch.object(runtime, 'open_feedback') as normal, patch(
                        'app.hardware.CanFeedback') as factory:
                    self.assertIs(runtime.feedback_for(settings), normal.return_value)
                    normal.assert_called_once_with()
                    factory.assert_not_called()


class FakeRuntime(HardwareRuntime):
    def __init__(self, workspace, failure=None):
        super().__init__(workspace)
        self.drive_window = True
        self.failure = failure
        self.calls = []
        self.children = []
        self.online = False

    def preflight(self, settings):
        return self.failure != 'preflight', '隔离预检'

    def master_online(self):
        return self.online

    def graph(self):
        return {'/foreign'} if self.failure == 'foreign' else {'/rosout'}

    def spawn(self, command, settings, log_directory):
        entry = 'master' if command[0] == 'roscore' else Path(command[1]).stem
        if command[0] == 'roslaunch':
            entry = Path(command[-1]).stem if len(command) == 3 else 'imu'
        self.calls.append(entry)
        self.online |= entry == 'master'
        if entry == 'hardware_probe':
            failed_topics = {'imu': '/imu/data', 'ekf': '/odometry/filtered'}
            report = dict(topics={name: {'ready': True, 'hz': 50} for name in command[3:]
                                  if name != failed_topics.get(self.failure)},
                          tf=True, fault=None)
        elif entry == 'drive_worker':
            report = dict(ready=True, driver_connected=True, protocol='v2')
        else:
            report = None
        if entry == self.failure:
            code = 'raise SystemExit(7)'
        elif report:
            code = 'import time\nwhile True:\n print(' + repr(json.dumps(report)) + ',flush=True)\n time.sleep(.05)'
        else:
            code = 'import time;time.sleep(30)'
        code = ('import signal, sys\n'
                'signal.signal(signal.SIGINT, lambda *args: sys.exit(0))\n'
                'print("sim-ready", flush=True)\n' + code)
        child = subprocess.Popen([sys.executable, '-c', code], start_new_session=True,
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.children.append(child)
        if child.stdout.readline().strip() != 'sim-ready':
            raise RuntimeError('模拟进程启动握手失败')
        return child


class HardwareSessionTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.workspace = Path(self.temporary.name)
        launch = self.workspace / 'launch'
        launch.mkdir()
        name = 'scout_mini_hi12h3_ekf.launch'
        (launch / name).write_bytes((CONSOLE.parent / 'launch' / name).read_bytes())
        self.profiles = {key: {'startup_timeout': 2} for key in ('s0', 's1')}

    def wait_running(self, session):
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and session.phase not in ('RUNNING', 'ERROR'):
            time.sleep(.02)
        self.assertEqual(session.phase, 'RUNNING', session.error)

    def test_safety_loss_must_outlast_debounce_and_timers_stay_independent(self):
        session = HardwareSession(FakeRuntime(self.workspace), self.profiles)
        self.assertFalse(session._sustained('ready', False))
        self.assertFalse(session._sustained('ready', True))
        self.assertFalse(session._sustained('ready', False))
        session.unhealthy_since['ready'] -= SAFETY_DEBOUNCE
        self.assertTrue(session._sustained('ready', False))
        self.assertFalse(session._sustained('connected', False))
        session.unhealthy_since['connected'] -= SAFETY_DEBOUNCE
        self.assertTrue(session._sustained('connected', False))
        self.assertFalse(session._sustained('ready', True))
        self.assertTrue(session._sustained('connected', False))

    def test_s1_start_and_stop_order_and_config(self):
        runtime = FakeRuntime(self.workspace)
        session = HardwareSession(runtime, self.profiles)
        session.start(HardwareSettings(scenario='s1', confirm_drive=True, frequency=23, imu_yaw=.4))
        self.addCleanup(session.wait_until_finished, 5)
        self.addCleanup(session.stop)
        self.wait_running(session)
        self.assertEqual(runtime.calls, ['master', 'hardware_probe', 'drive_worker', 'scout', 'imu', 'ekf'])
        self.assertFalse(session.snapshot()['motion_allowed'])
        session.stop()
        session.wait_until_finished(5)
        self.assertEqual(session.phase, 'IDLE')
        self.assertTrue(all(child.poll() is not None for child in runtime.children))
        tree = ET.parse(session.log_directory / 'ekf.launch')
        self.assertEqual(yaml.safe_load(tree.find("node[@name='scout_ekf']/rosparam").text)['frequency'], 23)
        self.assertEqual(tree.find("arg[@name='imu_yaw']").get('default'), '0.4')
        self.assertFalse(tree.findall('include'))

    def test_failed_stage_foreign_graph_and_preflight_rollback(self):
        for failure, forbidden in [('imu', 'ekf'), ('foreign', 'scout'), ('preflight', 'master'),
                                   ('drive_worker', 'scout')]:
            with self.subTest(failure=failure):
                runtime = FakeRuntime(self.workspace, failure)
                session = HardwareSession(runtime, self.profiles)
                session.start(HardwareSettings(scenario='s1', confirm_drive=True))
                session.wait_until_finished(5)
                self.assertEqual(session.phase, 'ERROR', session.error)
                self.assertNotIn(forbidden, runtime.calls)
                self.assertTrue(all(child.poll() is not None for child in runtime.children))

    def test_shared_resource_lock_and_static_authorization(self):
        runtime = FakeRuntime(self.workspace)
        session = HardwareSession(runtime, self.profiles)
        with self.assertRaises(RuntimeError):
            session.start(HardwareSettings(scenario='s1'))
        lock = self.workspace / 'data/logs/fastlio2/start.lock'
        lock.parent.mkdir(parents=True)
        with lock.open('w') as stream:
            fcntl.flock(stream, fcntl.LOCK_EX)
            session.start(HardwareSettings(scenario='s1', confirm_drive=True))
            session.wait_until_finished(3)
        self.assertIn('资源锁', session.error)
        self.assertEqual(runtime.calls, [])

    def test_s0_driver_config_and_passive_can_without_ros(self):
        runtime = FakeRuntime(self.workspace)
        session = HardwareSession(runtime, self.profiles)
        with patch.object(runtime, 'open_feedback') as open_feedback:
            open_feedback.return_value.sample.return_value = 'v2'
            session.start(HardwareSettings())
            self.addCleanup(session.wait_until_finished, 5)
            self.addCleanup(session.stop)
            self.wait_running(session)
            self.assertEqual(runtime.calls, [])
            self.assertEqual(session.snapshot()['can_protocol'], 'v2')
            open_feedback.return_value.diagnostic = 'CAN 0x211 歧义'
            open_feedback.return_value.sample.return_value = None
            session.wait_until_finished(3)
            self.assertIn('0x211', session.error)
            self.assertEqual(session.phase, 'ERROR')
        write_configs(self.workspace, self.workspace, HardwareSettings(modules=['scout']), '/private/final')
        root = ET.parse(self.workspace / 'scout.launch')
        self.assertEqual(root.find('group/remap').get('to'), '/private/final')
        self.assertEqual(root.find(".//arg[@name='pub_tf']").get('value'), 'true')

    def test_s0_explicit_v2_only_receives_without_ros_or_control(self):
        runtime = FakeRuntime(self.workspace)
        runtime.can_inspection_profile = 'scout-mini-v2'
        session = HardwareSession(runtime, self.profiles)
        with patch('app.hardware.check_interface'), patch('app.hardware.CanFeedback') as factory:
            factory.return_value.sample.return_value = 'v2'
            factory.return_value.diagnostic = None
            session.start(HardwareSettings(modules=['can']))
            try:
                self.wait_running(session)
                self.assertEqual(runtime.calls, [])
                self.assertFalse(session.snapshot()['motion_allowed'])
                self.assertEqual(session.snapshot()['can_protocol'], 'v2')
                self.assertIsNone(session.ipc_dir)
                factory.assert_called_once_with(profile='scout-mini-v2')
            finally:
                session.stop()
                session.wait_until_finished(5)
            factory.return_value.close.assert_called_once()


    def test_guard_process_exit_rolls_back_static_driver(self):
        runtime = FakeRuntime(self.workspace)
        session = HardwareSession(runtime, self.profiles)
        session.start(HardwareSettings(scenario='s1', confirm_drive=True))
        self.addCleanup(session.wait_until_finished, 5)
        self.addCleanup(session.stop)
        self.wait_running(session)
        session.children['safety'].kill()
        session.wait_until_finished(5)
        self.assertIn('safety 已退出', session.error)
        self.assertTrue(all(child.poll() is not None for child in runtime.children))

    def test_read_only_preflight_unknown_can_and_existing_master(self):
        runtime = HardwareRuntime(self.workspace)
        with patch.object(runtime, 'master_online', return_value=False):
            with patch.object(runtime, 'open_feedback', side_effect=RuntimeError('can0 不可用')):
                result = runtime.preflight(HardwareSettings())
                self.assertEqual(result, (False, 'can0 不可用'))
            with patch.object(runtime, 'open_feedback') as open_feedback:
                open_feedback.return_value.sample.return_value = None
                open_feedback.return_value.diagnostic = None
                with patch('app.hardware.time.monotonic', side_effect=[0, 0.02, 2]):
                    self.assertIn('系统及运动反馈', runtime.preflight(HardwareSettings())[1])
                open_feedback.return_value.close.assert_called_once()
                open_feedback.return_value.diagnostic = 'CAN 0x211 歧义'
                with patch('app.hardware.time.monotonic', side_effect=[0, 0.02, 2]):
                    self.assertEqual(runtime.preflight(HardwareSettings()), (False, 'CAN 0x211 歧义'))
        with patch.object(runtime, 'master_online', return_value=True):
            self.assertIn('外部 ROS Master', runtime.preflight(HardwareSettings())[1])

    def test_api_auth_and_motion_route_absent(self):
        hardware = HardwareSession(FakeRuntime(self.workspace), self.profiles)
        app = create_app(pin='local-test-pin', hardware=hardware)
        with TestClient(app) as client:
            self.assertEqual(client.get('/api/v1/hardware/session').status_code, 401)
            client.post('/api/v1/auth/login', json={'pin': 'local-test-pin'})
            self.assertTrue(client.post('/api/v1/hardware/preflight', json={}).json()['ok'])
            self.assertEqual(client.post('/api/v1/hardware/start', json={'scenario': 's1'}).status_code, 409)
            control = client.post('/api/v1/hardware/control', json={'action': 'drive', 'run_id': 'other'})
            self.assertEqual(control.status_code, 422)
            self.assertEqual(client.get('/api/v1/session').status_code, 200)


class ClockTest(unittest.TestCase):
    def test_input_regression_and_ros_wall_jump(self):
        integrity = Integrity()
        self.assertTrue(integrity.accept('/imu/data', 100, 100))
        self.assertFalse(integrity.accept('/imu/data', 99.9, 100.1))
        self.assertIn('回跳', integrity.fault)
        integrity = Integrity()
        integrity.clock(200, 10)
        integrity.clock(199.7, 10.1)
        self.assertEqual(integrity.fault, 'ROS 时钟跳变')
