import collections
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from app.can_feedback import CanFeedback, FRAME, SCOUT_MINI_V2_INSPECTION
from app.hardware import HardwareRuntime, HardwareSession, HardwareSettings


class Clock:
    now = 10.0


class QueuedFrames:
    def __init__(self, clock, system_phase, system_until, invalid_system, skip=()):
        self.clock = clock
        self.closed = False
        entries = []
        for index in range(150):
            at = 10.0 + index * 0.02
            entries.extend((at, FRAME.pack(identifier, 8, payload)) for identifier, payload in (
                (0x221, bytes(8)), (0x241, bytes.fromhex('aa 00 00 00 00 00 00 00'))))
        for index in range(15):
            elapsed = system_phase + index * 0.2
            if elapsed <= system_until and index not in skip:
                payload = '01 00 01 1b 00 00 00 00' if invalid_system else '00 00 01 1b 00 00 00 00'
                entries.append((10.0 + elapsed, FRAME.pack(0x211, 8, bytes.fromhex(payload))))
        self.frames = collections.deque(sorted(entries))

    def recvmsg(self, size):
        if not self.frames or self.frames[0][0] > self.clock.now + 1e-9:
            raise BlockingIOError
        return self.frames.popleft()[1], [], 0, None

    def close(self):
        self.closed = True


class ChangeEvent:
    def __init__(self, clock, delay):
        self.clock, self.delay, self.flag = clock, delay, False

    def set(self):
        self.flag = True

    def clear(self):
        self.flag = False

    def wait(self, seconds):
        if not self.flag:
            self.clock.now += seconds + self.delay
        return self.flag


class CancelAfterRunning:
    def __init__(self, session, clock, duration=0.6):
        self.session, self.clock, self.duration = session, clock, duration
        self.started = None

    def is_set(self):
        return False

    def wait(self, seconds):
        if self.started is None:
            self.started = self.clock.now
        self.clock.now += seconds
        return self.clock.now - self.started >= self.duration


class ReadOnlyRuntime(HardwareRuntime):
    def __init__(self, workspace, feedback):
        super().__init__(workspace)
        self.feedback = feedback
        self.spawned = []

    def preflight(self, settings):
        return True, 'mock preflight'

    def feedback_for(self, settings):
        return self.feedback

    def spawn(self, *args):
        self.spawned.append(args)
        raise AssertionError('CAN-only check must not start ROS or drivers')


class CanStartupTest(unittest.TestCase):
    def run_session(self, phase=0.1, system_until=3, invalid=False, delay=0.001, wall=-1e9,
                    run_for=0.6, skip=()):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        workspace, clock = Path(directory.name), Clock()
        clock.now = 10.0
        feedback = CanFeedback.__new__(CanFeedback)
        feedback.profile = SCOUT_MINI_V2_INSPECTION
        feedback.arrivals, feedback.polled = {}, None
        feedback.socket = QueuedFrames(clock, phase, system_until, invalid, skip)
        runtime = ReadOnlyRuntime(workspace, feedback)
        session = HardwareSession(runtime, {})
        session.settings = HardwareSettings(modules=['can'])
        session.profile.startup_timeout = 1.0
        session.log_directory = workspace / 'data/logs/console/replay'
        session.changed = ChangeEvent(clock, delay)
        session.cancel = CancelAfterRunning(session, clock, run_for)
        with patch('time.monotonic', side_effect=lambda: clock.now), patch('time.time', return_value=wall):
            session._run()
        self.assertTrue(feedback.socket.closed)
        self.assertEqual(runtime.spawned, [])
        self.assertFalse(session.snapshot()['motion_allowed'])
        return session, clock

    def test_nominal_feedback_starts_promptly_and_stays_healthy_for_all_phases(self):
        for phase in (0.01, 0.05, 0.1, 0.19):
            with self.subTest(system_phase=phase):
                session, clock = self.run_session(phase=phase)
                self.assertIsNone(session.error)
                self.assertEqual(session.phase, 'IDLE')
                self.assertIsNotNone(session.cancel.started)
                self.assertLessEqual(session.cancel.started - 10.0, phase + 0.04)
                self.assertGreaterEqual(clock.now - session.cancel.started, 0.6)

    def test_missing_system_frame_still_times_out(self):
        session, clock = self.run_session(system_until=0)
        self.assertIn('就绪超时', session.error)
        self.assertEqual(session.phase, 'ERROR')
        self.assertGreaterEqual(clock.now, 11.0)
        self.assertIsNone(session.cancel.started)

    def test_invalid_system_frame_still_times_out(self):
        session, _ = self.run_session(invalid=True)
        self.assertIn('就绪超时', session.error)
        self.assertIsNone(session.cancel.started)

    def test_system_frame_loss_after_start_still_fails_closed(self):
        session, _ = self.run_session(system_until=0.31, run_for=1.2)
        self.assertIsNotNone(session.cancel.started)
        self.assertIn('0x211', session.error)
        self.assertEqual(session.phase, 'ERROR')

    def test_single_lost_system_frame_does_not_tear_down_session(self):
        session, _ = self.run_session(skip={2}, run_for=1.2)
        self.assertIsNotNone(session.cancel.started)
        self.assertIsNone(session.error)
        self.assertEqual(session.phase, 'IDLE')

    def test_scheduler_stalls_cannot_rearm_queued_feedback(self):
        session, _ = self.run_session(delay=0.3)
        self.assertIn('就绪超时', session.error)
        self.assertIsNone(session.cancel.started)

    def test_wall_clock_value_does_not_change_monotonic_startup(self):
        for wall in (-1e9, 1e12):
            with self.subTest(wall=wall):
                session, _ = self.run_session(wall=wall)
                self.assertIsNone(session.error)
