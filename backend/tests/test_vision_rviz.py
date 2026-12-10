"""Viewer topic regression without starting RViz, ROS or a camera."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import yaml

from app.config import CONSOLE
from app.vision import S5Settings, S6Settings, VisionRuntime, VisionSession


class VisionRvizTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="vision-rviz-")
        self.addCleanup(self.temp.cleanup)
        self.workspace = Path(self.temp.name)
        self.template = self.workspace / "src/orb_slam3_ros/config/orb_slam3_no_imu.rviz"
        self.template.parent.mkdir(parents=True)
        self.template.write_bytes(
            (CONSOLE.parent / "src/orb_slam3_ros/config/orb_slam3_no_imu.rviz").read_bytes()
        )
        self.runtime = VisionRuntime(self.workspace)
        self.runtime.spawn = Mock(side_effect=AssertionError("must not start real processes"))

    def session(self, settings=S5Settings()):
        session = VisionSession(self.runtime, {})
        session.s5_settings = settings
        session.phase = "RUNNING"
        session._start_rviz = Mock()
        return session

    def test_live_modes_resolve_template_topics_to_actual_publishers(self):
        original = self.template.read_bytes()
        displays = yaml.safe_load(original)["Visualization Manager"]["Displays"]
        for mode, node in (("stereo", "/zed2i_live_stereo"),
                           ("stereo_inertial", "/zed2i_live_stereo_inertial")):
            with self.subTest(mode=mode):
                cmd = self.runtime.s5_rviz_command(S5Settings(mode=mode))
                remaps = dict(arg.split(":=", 1) for arg in cmd if ":=" in arg)
                resolved = {}
                for display in displays:
                    topic = display.get("Image Topic", display.get("Topic", display.get("Marker Topic")))
                    resolved[display["Name"]] = remaps.get(topic, topic)
                self.assertEqual(resolved["tracking img"], node + "/tracking_image")
                self.assertEqual(resolved["raw left img"], "/camera/left/image_rect")
                self.assertEqual(resolved["tracked points"], node + "/tracked_points")
                self.assertEqual(resolved["all points"], node + "/all_points")
                self.assertEqual(resolved["kf markers"], node + "/kf_markers")
                self.assertEqual(cmd[cmd.index("-d") + 1], str(self.template))
        self.assertEqual(self.template.read_bytes(), original)

    @patch.dict("os.environ", {"DISPLAY": ":mock"})
    def test_toggle_opens_mapped_viewer_and_closes_only_that_child(self):
        session = self.session()
        master, orb = Mock(), Mock()
        session.children = {"master": master, "orbslam3": orb}
        session.toggle_rviz()
        cmd = session._start_rviz.call_args.args[0]
        self.assertIn("/orb_slam3/tracking_image:=/zed2i_live_stereo_inertial/tracking_image", cmd)
        self.assertEqual(session.children, {"master": master, "orbslam3": orb})
        child = Mock()
        child.poll.return_value = None
        session.children["rviz"] = child
        session._stop_rviz = Mock()
        session.toggle_rviz()
        session._stop_rviz.assert_called_once_with(child)
        session._start_rviz.assert_called_once()
        self.runtime.spawn.assert_not_called()

    @patch.dict("os.environ", {"DISPLAY": ":mock"})
    def test_raw_unavailable_does_not_disable_tracking_and_is_explained(self):
        for settings in (S5Settings(mode="stereo"), S5Settings(enable_record_topics=False)):
            with self.subTest(settings=settings):
                session = self.session(settings)
                session.toggle_rviz()
                self.assertTrue(any("未发布原始左图" in line["line"] for line in session.logs))
                self.assertTrue(any("/tracking_image:=" in arg for arg in session._start_rviz.call_args.args[0]))

    def test_missing_template_preserves_default_viewer_fallback(self):
        self.template.unlink()
        cmd = self.runtime.s5_rviz_command(S5Settings())
        self.assertEqual(cmd[:2], ["rviz", "__name:=s5_console_rviz"])
        self.assertNotIn("-d", cmd)

    @patch.dict("os.environ", {"DISPLAY": ":mock"})
    def test_s6_keeps_its_own_viewer_and_auto_detect_camera_default(self):
        session = self.session()
        session.active_scenario = "s6"
        session.toggle_rviz()
        session._start_rviz.assert_called_once_with(["roslaunch", "vins", "vins_rviz.launch"])
        self.assertEqual(S6Settings().serial_number, 0)

    def test_running_and_display_guards_still_block_viewer(self):
        session = self.session()
        session.phase = "IDLE"
        with self.assertRaises(RuntimeError):
            session.toggle_rviz()
        session.phase = "RUNNING"
        with patch.dict("os.environ", {"DISPLAY": ""}):
            with self.assertRaisesRegex(RuntimeError, "DISPLAY"):
                session.toggle_rviz()
        session._start_rviz.assert_not_called()


if __name__ == "__main__":
    unittest.main()
