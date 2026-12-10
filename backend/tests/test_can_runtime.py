"""Runtime build proof and corrected auto protocol classification, without hardware."""
import hashlib
import json
import os
from pathlib import Path
import socket
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from app.can_feedback import CanFeedback, runtime_checksum_validation, _strict_v1_decoder
from app.hardware import HardwareRuntime, HardwareSettings
from tests.test_hardware import FrameQueue


class RuntimeValidationTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.selected = {
            'scout_base': self.root / 'src/scout_ros/scout_base',
            'scout_bringup': self.root / 'src/scout_ros/scout_bringup',
            'ugv_sdk': self.root / 'src/ugv_sdk',
            'node': self.root / 'devel/lib/scout_base/scout_base_node',
            'sdk': self.root / 'devel/lib/libugv_sdk.so',
        }
        for key in ('node', 'sdk'):
            path = self.selected[key]
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(key.encode())
        self.receipt = self.root / 'console/runtime/scout_can_validation.json'
        self.receipt.parent.mkdir(parents=True)
        self.record = {
            'schema_version': 1,
            'checks': {'v1_receive': True, 'unknown_exit': True, 'zero_output': True},
            'sha256': {k: hashlib.sha256(self.selected[k].read_bytes()).hexdigest() for k in ('node', 'sdk')},
        }
        self.receipt.write_text(json.dumps(self.record))

    def validate(self):
        with patch('app.can_feedback._selected_scout_runtime', return_value=self.selected), patch(
                'app.can_feedback._strict_v1_decoder', return_value=True):
            return runtime_checksum_validation(self.root)

    def test_matching_pair_requires_actual_decoder_probe(self):
        self.assertEqual(self.validate(), (True, None))
        with patch('app.can_feedback._selected_scout_runtime', return_value=self.selected), patch(
                'app.can_feedback._strict_v1_decoder', return_value=False):
            self.assertFalse(runtime_checksum_validation(self.root)[0])

    def test_no_receipt_or_symlink_never_resolves_or_probes(self):
        self.receipt.unlink()
        for symlink in (False, True):
            if symlink:
                target = self.root / 'foreign.json'
                target.write_text(json.dumps(self.record))
                self.receipt.symlink_to(target)
            with patch('app.can_feedback._selected_scout_runtime') as resolve:
                self.assertFalse(runtime_checksum_validation(self.root)[0])
                resolve.assert_not_called()

    def test_changed_node_or_sdk_is_rejected_before_loading(self):
        for key in ('node', 'sdk'):
            with self.subTest(key=key):
                self.selected[key].write_text('changed')
                self.assertFalse(self.validate()[0])
                self.selected[key].write_bytes(key.encode())

    def test_ros_overlay_and_ambiguous_resolution_are_rejected(self):
        original = self.selected['scout_base']
        self.selected['scout_base'] = self.root / 'other/scout_base'
        self.assertFalse(self.validate()[0])
        self.selected['scout_base'] = original
        with patch('app.can_feedback._selected_scout_runtime', side_effect=ValueError('multiple nodes')):
            self.assertFalse(runtime_checksum_validation(self.root)[0])

    def test_partial_or_corrupt_record_does_not_enable_auto(self):
        for check in self.record['checks']:
            self.record['checks'][check] = False
            self.receipt.write_text(json.dumps(self.record))
            self.assertFalse(self.validate()[0])
            self.record['checks'][check] = True
        self.receipt.write_text('invalid json')
        self.assertFalse(self.validate()[0])

    def test_probe_exception_and_timeout_fail_closed(self):
        for error in (OSError('mock load error'), subprocess.TimeoutExpired('probe', 3)):
            with self.subTest(error=error), patch(
                    'app.can_feedback._selected_scout_runtime', return_value=self.selected), patch(
                    'app.can_feedback._strict_v1_decoder', side_effect=error):
                self.assertFalse(runtime_checksum_validation(self.root)[0])

    def test_s1_unknown_runtime_blocks_before_any_can_or_driver(self):
        runtime = HardwareRuntime(self.root)
        with patch.object(runtime, 'master_online', return_value=False), patch(
                'app.hardware.runtime_checksum_validation', return_value=(False, '未验证')), patch(
                'app.hardware.CanFeedback') as factory:
            for settings in (HardwareSettings(scenario='s1'), HardwareSettings(modules=['scout'])):
                ok, detail = runtime.preflight(settings)
                self.assertFalse(ok)
                self.assertIn('配套构建验证', detail)
            factory.assert_not_called()

    @unittest.skipUnless(os.environ.get('QA_FIXED_SDK') and os.environ.get('QA_OLD_SDK'),
                         'requires independently built old/fixed SDK libraries')
    def test_real_loaded_sdk_checksum_behavior_controls_proof(self):
        self.assertFalse(_strict_v1_decoder(Path(os.environ['QA_OLD_SDK'])))
        self.assertTrue(_strict_v1_decoder(Path(os.environ['QA_FIXED_SDK'])))


class CorrectedAutoTest(unittest.TestCase):
    def feedback(self, validated=True):
        result = CanFeedback.__new__(CanFeedback)
        result.profile = 'auto'
        result.strict_v1 = validated
        result.socket = FrameQueue()
        result.arrivals, result.polled = {}, None
        result.sample(1)
        return result

    def valid_v2(self, feedback, system=True, motion=True):
        if system:
            feedback.socket.push_raw(0x211, '00 00 00 f8 00 00 00 00')
        if motion:
            feedback.socket.push_raw(0x221, '00 00 00 00 00 00 00 00')

    def test_actual_v2_sample_needs_verified_runtime_and_both_feedback_types(self):
        for validated, expected in ((False, None), (True, 'v2')):
            feedback = self.feedback(validated)
            self.valid_v2(feedback)
            self.assertEqual(feedback.sample(1.02), expected)
        feedback = self.feedback()
        self.valid_v2(feedback, motion=False)
        self.assertIsNone(feedback.sample(1.02))

    def test_wire_valid_shared_reply_cannot_establish_or_refresh_system_evidence(self):
        feedback = self.feedback()
        feedback.socket.push_raw(0x211, '00 00 00 00 00 00 01 1c')
        self.valid_v2(feedback, system=False)
        self.assertIsNone(feedback.sample(1.02))
        self.valid_v2(feedback)
        self.assertEqual(feedback.sample(1.04), 'v2')
        system_at = feedback.arrivals[0x211]
        feedback.socket.push_raw(0x211, '00 00 00 00 00 00 01 1c')
        self.valid_v2(feedback, system=False)
        self.assertEqual(feedback.sample(1.06), 'v2')
        self.assertEqual(feedback.arrivals[0x211], system_at)
        self.valid_v2(feedback, system=False)
        self.assertIsNone(feedback.sample(1.29))

    def test_system_and_motion_age_independently(self):
        for missing in ('system', 'motion'):
            feedback = self.feedback()
            self.valid_v2(feedback)
            self.assertEqual(feedback.sample(1.02), 'v2')
            self.valid_v2(feedback, system=missing != 'system', motion=missing != 'motion')
            self.assertIsNone(feedback.sample(1.28))

    def test_v1_mixed_echo_and_bad_frame_limits_remain(self):
        feedback = self.feedback()
        feedback.socket.push(0x151, 0x131)
        self.assertEqual(feedback.sample(1.02), 'v1')
        self.valid_v2(feedback)
        self.assertIsNone(feedback.sample(1.04))
        for flags in (socket.MSG_DONTROUTE, socket.MSG_TRUNC):
            feedback = self.feedback()
            feedback.socket.push_raw(0x211, '00 00 00 f8 00 00 00 00', flags=flags)
            self.valid_v2(feedback, system=False)
            self.assertIsNone(feedback.sample(1.02))
        for length in (0, 7, 9, 15):
            feedback = self.feedback()
            feedback.socket.push_raw(0x211, '00 00 00 f8 00 00 00 00', length=length)
            self.valid_v2(feedback, system=False)
            self.assertIsNone(feedback.sample(1.02))

    def test_128_frame_boundary_does_not_refresh_ambiguous_system(self):
        feedback = self.feedback()
        self.valid_v2(feedback)
        self.assertEqual(feedback.sample(1.02), 'v2')
        system_at = feedback.arrivals[0x211]
        for _ in range(128):
            feedback.socket.push_raw(0x211, '00 00 00 00 00 00 01 1c')
        self.assertEqual(feedback.sample(1.04), 'v2')
        self.assertEqual(feedback.arrivals[0x211], system_at)
        for _ in range(129):
            feedback.socket.push_raw(0x211, '00 00 00 00 00 00 01 1c')
        self.assertIsNone(feedback.sample(1.06))


if __name__ == '__main__':
    unittest.main()
