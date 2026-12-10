"""Targeted offline tests for #18: isolating S5 ORB-SLAM3 working directory and temp_map.osa."""
import json
import os
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from app.config import CONSOLE
from app.results import PendingResults
from app.vision import S5Settings, S6Settings, VisionRuntime, VisionSession, detect_zed_serial_numbers


class FakeS5Runtime(VisionRuntime):
    """Offline VisionRuntime that substitutes master, probe, and orbslam3 with tiny Python scripts."""

    def __init__(self, workspace: Path, *, write_poses: bool = True, crash_on_start: bool = False,
                 actual_sn: int = 34620332):
        super().__init__(workspace)
        self.write_poses = write_poses
        self.crash_on_start = crash_on_start
        self.actual_sn = actual_sn
        self._master_ready = False
        self.spawn_records = []

    def master_online(self):
        return self._master_ready

    def master_command(self):
        return [
            sys.executable, "-c",
            "import signal, time; signal.signal(signal.SIGINT, lambda *_: exit(0)); time.sleep(30)",
        ]

    def preflight_s5(self, settings: S5Settings):
        return True, f"offline S5 preflight ok ({settings.mode})"

    def spawn(self, command, settings, log_directory, cwd=None, ros_home=None):
        self.spawn_records.append((list(command), cwd, ros_home))
        if command and command[0] == sys.executable and len(command) >= 2 and command[1].endswith("vision_probe.py"):
            topics = command[4:]
            payload = {
                "topics": {
                    topic: {"hz": 30.0, "age": 0.02, "count": 10, "ready": True}
                    for topic in topics
                },
                "tf": True,
            }
            script = (
                "import json, signal, time\n"
                "signal.signal(signal.SIGINT, lambda *_: exit(0))\n"
                f"line = json.dumps({payload!r})\n"
                "while True:\n"
                "    print(line, flush=True)\n"
                "    time.sleep(0.05)\n"
            )
            return super().spawn([sys.executable, "-c", script], settings, log_directory)

        if command and command[0] == "roslaunch":
            launch_path = Path(command[-1])
            root = ET.parse(launch_path).getroot()
            args = {elem.get("name"): elem.get("default") for elem in root.findall("arg")}
            traj_out = args["output_dir"]
            csv_out = args["csv_output_dir"]
            if self.crash_on_start:
                script = (
                    "from pathlib import Path\n"
                    "Path('temp_map.osa').write_bytes(b'CRASH_MAP')\n"
                    "raise SystemExit(2)\n"
                )
            else:
                poses_text = "1.0 0 0 0 0 0 0 1\n2.0 0.5 0 0 0 0 0 1\n" if self.write_poses else ""
                atlas_name = (
                    "temp_map.osa"
                    if root.find("node[@name='zed2i_live_stereo']") is not None
                    else "temp_map_inertial.osa"
                )
                script = (
                    "import os, signal, time\n"
                    "from pathlib import Path\n"
                    f"Path({csv_out!r}, 'slam_odometry_1.csv').write_text('1.0,0,0,0\\n', encoding='utf-8')\n"
                    "def on_stop(*_):\n"
                    "    assert os.getcwd() == os.environ.get('ROS_HOME'), (os.getcwd(), os.environ.get('ROS_HOME'))\n"
                    f"    Path({atlas_name!r}).write_bytes(b'OSA_BINARY_PAYLOAD')\n"
                    f"    text = {poses_text!r}\n"
                    "    if text:\n"
                    f"        Path({traj_out!r}, 'CameraTrajectory.txt').write_text(text, encoding='utf-8')\n"
                    f"        Path({traj_out!r}, 'KeyFrameTrajectory.txt').write_text(text, encoding='utf-8')\n"
                    "    raise SystemExit(0)\n"
                    "signal.signal(signal.SIGINT, on_stop)\n"
                    f"print('ZED opened. SN={self.actual_sn}, model=ZED 2i, res=1280x720, fps=30.0', flush=True)\n"
                    "time.sleep(30)\n"
                )
            return super().spawn([sys.executable, "-c", script], settings, log_directory, cwd=cwd, ros_home=ros_home)

        child = super().spawn(command, settings, log_directory, cwd=cwd, ros_home=ros_home)
        self._master_ready = True
        return child


class VisionS5CwdTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="vision-s5-cwd-")
        self.addCleanup(self.temp.cleanup)
        self.workspace = Path(self.temp.name) / "ws"
        self.fake_home = Path(self.temp.name) / "home"
        self.fake_home.mkdir()
        (self.fake_home / ".ros").mkdir()
        self.workspace.mkdir()
        (self.workspace / "data").mkdir()

        # Copy the real S5 launch templates and calibration filenames into the isolated temp workspace.
        real_ws = CONSOLE.parent
        for rel in (
            "src/orb_slam3_ros/launch/zed2i_live_stereo.launch",
            "src/orb_slam3_ros/launch/zed2i_live_stereo_inertial.launch",
            "src/orb_slam3_ros/config/Stereo/zed2i_SN30889677_HD.yaml",
            "src/orb_slam3_ros/config/Stereo-Inertial/zed2i_SN30889677_HD_inertial.yaml",
        ):
            dst = self.workspace / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            dst.write_bytes((real_ws / rel).read_bytes())

        self.profiles = {
            "s5": {
                "default_output_dir": "data/trajectories/orbslam3",
                "allowed_output_roots": ["data"],
                "minimum_free_bytes": 0,
                "startup_timeout": 5,
            },
            "s6": {
                "default_output_dir": "data/trajectories/vins",
                "allowed_output_roots": ["data"],
                "minimum_free_bytes": 0,
                "startup_timeout": 5,
            },
        }

    def test_s5_launch_sets_ros_home_cwd_and_preserves_paths(self):
        from app.vision import write_s5_launch

        for mode, yaml_name, node_name in (
            ("stereo", "zed2i_SN30889677_HD.yaml", "zed2i_live_stereo"),
            ("stereo_inertial", "zed2i_SN30889677_HD_inertial.yaml", "zed2i_live_stereo_inertial"),
        ):
            with self.subTest(mode=mode):
                run_dir = self.workspace / "data/logs/console" / f"s5_launch_{mode}"
                cfg_dir = run_dir / "cfg"
                traj_out = run_dir / "traj_out"
                csv_out = run_dir / "csv_out"
                for d in (cfg_dir, traj_out, csv_out):
                    d.mkdir(parents=True)
                settings = S5Settings(mode=mode, settings_yaml=yaml_name)
                launch_path = write_s5_launch(self.workspace, cfg_dir, traj_out, csv_out, settings)
                root = ET.parse(launch_path).getroot()
                slam_node = root.find(f"node[@name='{node_name}']")
                self.assertIsNotNone(slam_node)
                self.assertEqual(slam_node.get("cwd"), "ROS_HOME")
                self.assertIsNone(root.find("node[@name='rviz']"))
                params = {p.get("name"): p.get("value") for p in slam_node.findall("param")}
                self.assertEqual(params["voc_file"], "$(find orb_slam3_ros)/orb_slam3/Vocabulary/ORBvoc.txt.bin")
                self.assertTrue(Path(params["settings_file"]).is_file())
                self.assertTrue(params["settings_file"].endswith(yaml_name))
                args = {a.get("name"): a.get("default") for a in root.findall("arg")}
                self.assertEqual(args["output_dir"], str(traj_out))
                self.assertEqual(args["csv_output_dir"], str(csv_out))

    def test_s5_launch_dump_params_under_isolated_cwd_and_ros_home(self):
        from app.vision import write_s5_launch

        run_dir = self.workspace / "data/logs/console/s5_dump_check"
        cfg_dir = run_dir / "cfg"
        traj_out = run_dir / "traj_out"
        csv_out = run_dir / "csv_out"
        work_dir = run_dir / "orbslam3_cwd"
        for d in (cfg_dir, traj_out, csv_out, work_dir):
            d.mkdir(parents=True)

        settings = S5Settings(mode="stereo_inertial", settings_yaml="zed2i_SN30889677_HD_inertial.yaml")
        launch_path = write_s5_launch(self.workspace, cfg_dir, traj_out, csv_out, settings)

        env = dict(os.environ, ROS_HOME=str(work_dir), ROS_LOG_DIR=str(run_dir / "ros"),
                   ROS_MASTER_URI="http://127.0.0.1:1")
        result = subprocess.run(
            ["bash", "-lc",
             "source /opt/ros/noetic/setup.bash && source /home/gt/catkin_ws/devel/setup.bash && "
             "roslaunch --dump-params \"$1\"",
             "--", str(launch_path)],
            cwd=work_dir,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=20,
        )
        self.assertEqual(result.returncode, 0, msg=result.stderr)
        self.assertIn("/zed2i_live_stereo_inertial/voc_file", result.stdout)
        self.assertIn("ORBvoc.txt.bin", result.stdout)
        self.assertIn(str(traj_out), result.stdout)
        self.assertIn(str(csv_out), result.stdout)
        self.assertIn("zed2i_SN30889677_HD_inertial.yaml", result.stdout)

    def test_roslaunch_nodeprocess_resolves_actual_node_cwd_to_isolated_ros_home(self):
        from app.vision import write_s5_launch

        for mode, yaml_name, node_name in (
            ("stereo", "zed2i_SN30889677_HD.yaml", "zed2i_live_stereo"),
            ("stereo_inertial", "zed2i_SN30889677_HD_inertial.yaml", "zed2i_live_stereo_inertial"),
        ):
            with self.subTest(mode=mode):
                run_dir = self.workspace / "data/logs/console" / f"s5_nodeproc_{mode}"
                cfg_dir = run_dir / "cfg"
                traj_out = run_dir / "traj_out"
                csv_out = run_dir / "csv_out"
                work_dir = run_dir / "orbslam3_cwd"
                for d in (cfg_dir, traj_out, csv_out, work_dir):
                    d.mkdir(parents=True)
                settings = S5Settings(mode=mode, settings_yaml=yaml_name)
                launch_path = write_s5_launch(self.workspace, cfg_dir, traj_out, csv_out, settings)
                env = dict(
                    os.environ,
                    HOME=str(self.fake_home),
                    ROS_HOME=str(work_dir),
                    ROS_LOG_DIR=str(run_dir / "ros"),
                    ROS_MASTER_URI="http://127.0.0.1:1",
                )
                probe_py = (
                    "import json, os, rospkg; "
                    "from roslaunch.config import load_config_default; "
                    "from roslaunch.nodeprocess import create_node_process; "
                    "cfg = load_config_default([os.environ['LAUNCH_FILE']], None); "
                    "node = [n for n in cfg.nodes if n.name == os.environ['NODE_NAME']][0]; "
                    "proc = create_node_process('test_run', node, cfg.master.uri); "
                    "effective = (os.path.dirname(proc.args[0]) if proc.cwd == 'node' else "
                    "os.getcwd() if proc.cwd == 'cwd' else rospkg.get_ros_home()); "
                    "print(json.dumps({'node_cwd_attr': proc.cwd, 'effective_cwd': effective, "
                    "'log_dir': rospkg.get_log_dir(), 'ros_home': rospkg.get_ros_home()}))"
                )
                env["LAUNCH_FILE"] = str(launch_path)
                env["NODE_NAME"] = node_name
                res = subprocess.run(
                    ["bash", "-lc",
                     "source /opt/ros/noetic/setup.bash && source /home/gt/catkin_ws/devel/setup.bash && "
                     "python3 -c \"$PROBE_PY\""],
                    cwd=work_dir,
                    env=dict(env, PROBE_PY=probe_py),
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                    timeout=20,
                )
                self.assertEqual(res.returncode, 0, msg=res.stderr)
                data = json.loads(res.stdout.strip().splitlines()[-1])
                self.assertEqual(data["node_cwd_attr"], "ROS_HOME")
                self.assertEqual(data["effective_cwd"], str(work_dir))
                self.assertEqual(data["ros_home"], str(work_dir))
                self.assertEqual(data["log_dir"], str(run_dir / "ros"))
                self.assertNotEqual(data["effective_cwd"], str(self.fake_home / ".ros"))

    def test_spawn_isolates_cwd_and_ros_home_and_rejects_escape(self):
        runtime = VisionRuntime(self.workspace)
        log_dir = self.workspace / "data/logs/console/s5_spawn_unit"
        work_dir = log_dir / "orbslam3_cwd"
        work_dir.mkdir(parents=True)

        child = runtime.spawn(
            [sys.executable, "-c",
             "import json, os; from pathlib import Path; "
             "Path('temp_map.osa').write_bytes(b'OK'); "
             "print(json.dumps({'cwd': os.getcwd(), 'ros_home': os.environ.get('ROS_HOME'), "
             "'ros_log': os.environ.get('ROS_LOG_DIR')}))"],
            S5Settings(),
            log_dir,
            cwd=work_dir,
            ros_home=work_dir,
        )
        with child.stdout:
            out = child.stdout.read()
        self.assertEqual(child.wait(timeout=5), 0)
        info = json.loads(out.strip())
        self.assertEqual(info["cwd"], str(work_dir.resolve()))
        self.assertEqual(info["ros_home"], str(work_dir.resolve()))
        self.assertEqual(info["ros_log"], str(log_dir / "ros"))
        self.assertTrue((work_dir / "temp_map.osa").is_file())
        self.assertFalse((self.workspace / "temp_map.osa").exists())

        outside = self.workspace / "outside"
        outside.mkdir()
        with self.assertRaisesRegex(ValueError, "本轮会话目录内"):
            runtime.spawn([sys.executable, "-c", "pass"], S5Settings(), log_dir, cwd=outside, ros_home=work_dir)
        linked = log_dir / "linked_cwd"
        linked.symlink_to(outside)
        with self.assertRaisesRegex(ValueError, "有效目录"):
            runtime.spawn([sys.executable, "-c", "pass"], S5Settings(), log_dir, cwd=linked, ros_home=work_dir)

    def test_s5_normal_stop_defer_save_and_discard_isolate_temp_map_osa(self):
        store = PendingResults(self.workspace)
        old_home = os.environ.get("HOME")
        os.environ["HOME"] = str(self.fake_home)
        try:
            # Run 1: defer_save=True -> save decision (explicit expected_serial_number mismatch triggers warning)
            rt1 = FakeS5Runtime(self.workspace, write_poses=True, actual_sn=34620332)
            s1 = VisionSession(rt1, self.profiles)
            s1.results = store
            s1.start_s5(S5Settings(
                mode="stereo",
                settings_yaml="zed2i_SN30889677_HD.yaml",
                expected_serial_number=30889677,
            ))
            self._wait_running(s1)
            s1.stop(defer_save=True)
            s1.wait_until_finished(timeout=10)
            snap1 = s1.snapshot()
            run1_dir = Path(snap1["log_directory"])
            self.assertEqual(snap1["phase"], "IDLE")
            self.assertEqual(snap1["save_status"], "awaiting_decision")
            self.assertIsNotNone(snap1["sn_warning"])
            self.assertTrue((run1_dir / "orbslam3_cwd" / "temp_map.osa").is_file())
            self.assertFalse((self.workspace / "temp_map.osa").exists())
            self.assertFalse((self.fake_home / ".ros" / "temp_map.osa").exists())
            pending_files = [p.name for p in (run1_dir / "pending-results").rglob("*") if p.is_file()]
            self.assertNotIn("temp_map.osa", pending_files)
            self.assertIn("CameraTrajectory.txt", pending_files)

            saved = store.decide(snap1["run_id"], "save")
            self.assertEqual(saved["state"], "saved")
            saved_dir = Path(saved["record"]["manifest_path"]).parent
            self.assertTrue((saved_dir / "CameraTrajectory.txt").is_file())
            self.assertFalse((saved_dir / "temp_map.osa").exists())

            # Run 2: defer_save=True -> discard decision
            rt2 = FakeS5Runtime(self.workspace, write_poses=True, actual_sn=34620332)
            s2 = VisionSession(rt2, self.profiles)
            s2.results = store
            s2.start_s5(S5Settings(mode="stereo", settings_yaml="zed2i_SN30889677_HD.yaml"))
            self._wait_running(s2)
            s2.stop(defer_save=True)
            s2.wait_until_finished(timeout=10)
            snap2 = s2.snapshot()
            run2_dir = Path(snap2["log_directory"])
            self.assertNotEqual(run1_dir, run2_dir)
            self.assertTrue((run2_dir / "orbslam3_cwd" / "temp_map.osa").is_file())
            self.assertFalse((self.fake_home / ".ros" / "temp_map.osa").exists())

            discarded = store.decide(snap2["run_id"], "discard")
            self.assertEqual(discarded["state"], "discarded")
            self.assertEqual(list((run2_dir / "pending-results").iterdir()), [])
        finally:
            if old_home is None:
                os.environ.pop("HOME", None)
            else:
                os.environ["HOME"] = old_home

    def test_temp_map_osa_alone_never_counts_as_saved_archive_or_valid_calibration(self):
        store = PendingResults(self.workspace)
        rt = FakeS5Runtime(self.workspace, write_poses=False, actual_sn=34620332)
        session = VisionSession(rt, self.profiles)
        session.results = store
        session.start_s5(S5Settings(
            mode="stereo",
            settings_yaml="zed2i_SN30889677_HD.yaml",
            expected_serial_number=30889677,
        ))
        self._wait_running(session)
        session.stop(defer_save=True)
        session.wait_until_finished(timeout=10)
        snap = session.snapshot()
        run_dir = Path(snap["log_directory"])
        self.assertTrue((run_dir / "orbslam3_cwd" / "temp_map.osa").is_file())
        self.assertIsNotNone(snap["sn_warning"])
        pending = store.pending()
        self.assertEqual(len(pending), 1)
        self.assertEqual(pending[0]["run_id"], snap["run_id"])
        saved = store.decide(snap["run_id"], "save")
        self.assertEqual(saved["record"]["status"], "diagnostics_only")
        self.assertIsNone(saved["record"]["map_path"])
        manifest = json.loads(Path(saved["record"]["manifest_path"]).read_text(encoding="utf-8"))
        self.assertTrue(manifest["sn_warning"])
        self.assertNotIn("temp_map.osa", [a["name"] for a in manifest["artifacts"]])

    def test_s5_abnormal_exit_still_isolates_temp_map_osa(self):
        store = PendingResults(self.workspace)
        rt = FakeS5Runtime(self.workspace, crash_on_start=True)
        session = VisionSession(rt, self.profiles)
        session.results = store
        session.start_s5(S5Settings(
            mode="stereo",
            settings_yaml="zed2i_SN30889677_HD.yaml",
            expected_serial_number=30889677,
        ))
        session.wait_until_finished(timeout=10)
        snap = session.snapshot()
        run_dir = Path(snap["log_directory"])
        self.assertEqual(snap["phase"], "ERROR")
        self.assertEqual(snap["save_status"], "failed")
        self.assertTrue((run_dir / "orbslam3_cwd" / "temp_map.osa").is_file())
        self.assertFalse((self.workspace / "temp_map.osa").exists())
        self.assertEqual(store.pending(), [])

    def test_s5_legacy_auto_archive_stereo_inertial_isolates_temp_map_osa(self):
        rt = FakeS5Runtime(self.workspace, write_poses=True, actual_sn=34620332)
        session = VisionSession(rt, self.profiles)
        session.start_s5(S5Settings(mode="stereo_inertial", settings_yaml="zed2i_SN30889677_HD_inertial.yaml"))
        self._wait_running(session)
        session.stop(defer_save=False)
        session.wait_until_finished(timeout=10)
        snap = session.snapshot()
        run_dir = Path(snap["log_directory"])
        self.assertEqual(snap["phase"], "IDLE")
        self.assertEqual(snap["save_status"], "saved")
        self.assertTrue((run_dir / "orbslam3_cwd" / "temp_map_inertial.osa").is_file())
        self.assertFalse((self.workspace / "temp_map_inertial.osa").exists())
        archived_dir = Path(snap["manifest_path"]).parent
        self.assertTrue((archived_dir / "CameraTrajectory.txt").is_file())
        self.assertFalse((archived_dir / "temp_map_inertial.osa").exists())

    def test_zed_auto_serial_detection_and_shared_calibration(self):
        # Defaults should auto-detect any connected ZED 2i without hardcoded SN.
        self.assertIsNone(S5Settings().expected_serial_number)
        self.assertEqual(S6Settings().serial_number, 0)

        # Read-only USB sysfs scanner should pick numeric VID 2b03 serials and ignore OV0001/other VIDs.
        usb_root = self.workspace / "mock_usb"
        (usb_root / "5-2.1.2").mkdir(parents=True)
        (usb_root / "5-2.1.2" / "idVendor").write_text("2b03\n", encoding="utf-8")
        (usb_root / "5-2.1.2" / "serial").write_text("34620332\n", encoding="utf-8")
        (usb_root / "6-2.1").mkdir(parents=True)
        (usb_root / "6-2.1" / "idVendor").write_text("2b03\n", encoding="utf-8")
        (usb_root / "6-2.1" / "serial").write_text("OV0001\n", encoding="utf-8")
        (usb_root / "1-1").mkdir(parents=True)
        (usb_root / "1-1" / "idVendor").write_text("046d\n", encoding="utf-8")
        (usb_root / "1-1" / "serial").write_text("99999999\n", encoding="utf-8")
        self.assertEqual(detect_zed_serial_numbers(usb_root), [34620332])

        # S5 with default expected_serial_number=None accepts any connected ZED using shared YAML with no warning.
        rt = FakeS5Runtime(self.workspace, write_poses=True, actual_sn=34620332)
        session = VisionSession(rt, self.profiles)
        session.start_s5(S5Settings(mode="stereo", settings_yaml="zed2i_SN30889677_HD.yaml"))
        self._wait_running(session)
        session.stop(defer_save=False)
        session.wait_until_finished(timeout=10)
        snap = session.snapshot()
        self.assertEqual(snap["detected_serial_number"], 34620332)
        self.assertIsNone(snap["sn_warning"])

        # S6 default serial_number=0 logs detected SN without mismatch warning, while explicit mismatch warns.
        session.active_scenario = "s6"
        session.s6_settings = S6Settings()
        session.detected_serial_number = None
        session.sn_warning = None
        session._add_log("vins", "ZED opened. SN=34620332")
        self.assertEqual(session.detected_serial_number, 34620332)
        self.assertIsNone(session.sn_warning)

        session.s6_settings = S6Settings(serial_number=30889677)
        session.sn_warning = None
        session._add_log("vins", "Serial Number: 34620332")
        self.assertIsNotNone(session.sn_warning)
        self.assertIn("34620332", session.sn_warning)

    @staticmethod
    def _wait_running(session: VisionSession, timeout: float = 5.0):
        import time
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            snap = session.snapshot()
            if snap["phase"] == "RUNNING" and snap["detected_serial_number"] is not None:
                return
            if snap["phase"] in ("ERROR", "IDLE"):
                raise AssertionError(f"session exited early: {snap}")
            time.sleep(0.05)
        raise AssertionError(f"session did not reach RUNNING: {session.snapshot()}")


if __name__ == "__main__":
    unittest.main()
