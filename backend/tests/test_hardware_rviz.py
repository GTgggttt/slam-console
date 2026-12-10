"""Isolated tests for S1 EKF / S0 Scout RViz odometry presets and live odometry telemetry."""
import math
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

import yaml

from app.config import CONSOLE
from app.hardware import HardwareRuntime, HardwareSession, HardwareSettings


class HardwareRvizAndOdometryTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix="hw-rviz-")
        self.addCleanup(self.tmp.cleanup)
        self.ws = Path(self.tmp.name)
        (self.ws / "src/rslidar_sdk/rviz").mkdir(parents=True)
        (self.ws / "src/rslidar_sdk/rviz/rviz.rviz").write_text("Visualization Manager:\n  Displays: []\n", encoding="utf-8")
        self.profiles = {
            "s0": {"startup_timeout": 15},
            "s1": {"startup_timeout": 20},
        }

    def _session(self, settings: HardwareSettings) -> HardwareSession:
        session = HardwareSession(HardwareRuntime(self.ws), self.profiles)
        session.settings = settings
        session.phase = "RUNNING"
        session._start_rviz = MagicMock()
        session._stop_rviz = MagicMock()
        return session

    def test_s1_and_s0_rviz_presets_define_odom_fixed_frame_and_odometry_displays(self):
        s1_cfg = yaml.safe_load((CONSOLE / "scenarios/rviz/s1_ekf.rviz").read_text(encoding="utf-8"))
        vm1 = s1_cfg["Visualization Manager"]
        self.assertEqual(vm1["Global Options"]["Fixed Frame"], "odom")
        self.assertEqual(vm1["Views"]["Current"]["Target Frame"], "base_link")
        displays1 = vm1["Displays"]
        classes1 = [d["Class"] for d in displays1]
        self.assertIn("rviz/Grid", classes1)
        self.assertIn("rviz/TF", classes1)
        self.assertIn("rviz/Axes", classes1)
        odom_topics1 = {d["Topic"] for d in displays1 if d["Class"] == "rviz/Odometry" and d.get("Enabled")}
        self.assertEqual(odom_topics1, {"/odometry/filtered", "/odom"})
        # Only built-in rviz/* displays should be used so no third-party RViz plugin is required.
        self.assertTrue(all(cls.startswith("rviz/") for cls in classes1))

        s0_cfg = yaml.safe_load((CONSOLE / "scenarios/rviz/s0_scout.rviz").read_text(encoding="utf-8"))
        vm0 = s0_cfg["Visualization Manager"]
        self.assertEqual(vm0["Global Options"]["Fixed Frame"], "odom")
        displays0 = vm0["Displays"]
        odom_topics0 = {d["Topic"] for d in displays0 if d["Class"] == "rviz/Odometry" and d.get("Enabled")}
        self.assertEqual(odom_topics0, {"/odom"})
        self.assertTrue(all(d["Class"].startswith("rviz/") for d in displays0))

    @patch.dict("os.environ", {"DISPLAY": ":mock"})
    def test_toggle_rviz_selects_expected_preset_for_s1_and_s0_modes(self):
        # S1 uses s1_ekf.rviz (with /odometry/filtered + /odom)
        s1 = self._session(HardwareSettings(scenario="s1"))
        s1.toggle_rviz()
        s1._start_rviz.assert_called_once_with([
            "rviz", "-d", str(CONSOLE / "scenarios/rviz/s1_ekf.rviz"), "__name:=hardware_console_rviz",
        ])

        # S0 with scout only uses s0_scout.rviz (with /odom)
        s0_scout = self._session(HardwareSettings(scenario="s0", modules=["scout"]))
        s0_scout.toggle_rviz()
        s0_scout._start_rviz.assert_called_once_with([
            "rviz", "-d", str(CONSOLE / "scenarios/rviz/s0_scout.rviz"), "__name:=hardware_console_rviz",
        ])

        # S0 with lidar preserves existing rslidar_sdk rviz config
        s0_lidar = self._session(HardwareSettings(scenario="s0", modules=["lidar"]))
        s0_lidar.toggle_rviz()
        s0_lidar._start_rviz.assert_called_once_with([
            "rviz", "-d", str(self.ws / "src/rslidar_sdk/rviz/rviz.rviz"), "__name:=hardware_console_rviz",
        ])

        # S0 with imu only falls back to default RViz without -d
        s0_imu = self._session(HardwareSettings(scenario="s0", modules=["imu"]))
        s0_imu.toggle_rviz()
        s0_imu._start_rviz.assert_called_once_with(["rviz", "__name:=hardware_console_rviz"])

    def test_snapshot_exposes_live_odometry_and_expires_when_stale(self):
        session = self._session(HardwareSettings(scenario="s1"))
        session.report = {
            "topics": {"/odometry/filtered": {"hz": 30.0, "ready": True}},
            "odometry": {
                "/odometry/filtered": {
                    "x": 1.25, "y": -0.4, "z": 0.0, "yaw_deg": 90.0, "vx": 0.2, "wz": 0.1,
                }
            },
            "tf": True,
            "fault": None,
        }
        session.report_at = time.monotonic()
        snap = session.snapshot()
        self.assertEqual(snap["odometry"]["/odometry/filtered"]["x"], 1.25)
        self.assertEqual(snap["odometry"]["/odometry/filtered"]["yaw_deg"], 90.0)

        # Stale report clears odometry readout
        session.report_at = time.monotonic() - 2.0
        stale = session.snapshot()
        self.assertEqual(stale["odometry"], {})

    def test_yaw_calculation_matches_quaternion_convention(self):
        # 90 deg around Z => qz = sin(pi/4), qw = cos(pi/4)
        qz = math.sin(math.pi / 4.0)
        qw = math.cos(math.pi / 4.0)
        yaw = math.degrees(math.atan2(2.0 * (qw * qz), 1.0 - 2.0 * (qz * qz)))
        self.assertAlmostEqual(yaw, 90.0, places=4)


if __name__ == "__main__":
    unittest.main()
