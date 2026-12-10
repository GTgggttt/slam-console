"""Offline tests for S5 camera resolution/FPS + SN30889677.conf calib, live preview/pose, and Scout chassis control."""
import configparser
import ipaddress
import json
import os
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from fastapi.testclient import TestClient
from pydantic import ValidationError

from app.config import CONSOLE, load_profile
from app.lan_security import LanSecurityPolicy
from app.main import _load_yaml_profiles, create_app
from app.session import Session
from app.vision import (
    ZED2I_SN30889677_CALIB,
    S5Settings,
    S6Settings,
    VisionRuntime,
    VisionSession,
    write_s5_launch,
    write_s5_settings_yaml,
)
from app.vision_probe import _encode_image_jpeg, _parse_argv, _parse_cli, _parse_cli_options
from tests.test_chassis_teleop import WORKER_HARNESS, _wait_ready_summary
from tests.test_s3 import OfflineRuntime


class VisionS5CalibrationAndPreviewTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="vision-s5-calib-")
        self.addCleanup(self.temp.cleanup)
        self.workspace = Path(self.temp.name) / "ws"
        self.workspace.mkdir()
        (self.workspace / "data").mkdir()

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

    def test_official_sn30889677_conf_matches_table_if_present(self):
        conf_path = Path("/home/gt/下载/SN30889677.conf")
        if not conf_path.is_file():
            self.skipTest("Official SN30889677.conf not present on host")
        parser = configparser.ConfigParser()
        parser.read(conf_path, encoding="utf-8")
        baseline_m = float(parser["STEREO"]["Baseline"]) / 1000.0
        for res_key, preset in ZED2I_SN30889677_CALIB.items():
            sec = parser[preset["conf_section"]]
            self.assertAlmostEqual(preset["fx"], float(sec["fx"]), places=5, msg=res_key)
            self.assertAlmostEqual(preset["fy"], float(sec["fy"]), places=5, msg=res_key)
            self.assertAlmostEqual(preset["cx"], float(sec["cx"]), places=5, msg=res_key)
            self.assertAlmostEqual(preset["cy"], float(sec["cy"]), places=5, msg=res_key)
            self.assertAlmostEqual(preset["baseline_m"], baseline_m, places=6, msg=res_key)
            self.assertAlmostEqual(preset["bf"], round(baseline_m * float(sec["fx"]), 4), places=4, msg=res_key)

    def test_resolution_fps_validation(self):
        for res, fps in (
            ("VGA", 15), ("VGA", 30), ("VGA", 60), ("VGA", 100),
            ("HD720", 15), ("HD720", 30), ("HD720", 60),
            ("HD1080", 15), ("HD1080", 30),
            ("HD2K", 15),
        ):
            s = S5Settings(camera_resolution=res, camera_fps=fps)
            self.assertEqual(s.camera_resolution, res)
            self.assertEqual(s.camera_fps, fps)

        for res, fps in (("HD720", 100), ("HD1080", 60), ("HD2K", 30), ("HD2K", 60)):
            with self.subTest(res=res, fps=fps):
                with self.assertRaises(ValidationError):
                    S5Settings(camera_resolution=res, camera_fps=fps)

    def test_generated_yaml_and_launch_preserve_opencv_filestorage_and_params(self):
        import cv2

        cases = (
            ("stereo", "zed2i_SN30889677_HD.yaml", "zed2i_live_stereo", "VGA", 100),
            ("stereo_inertial", "zed2i_SN30889677_HD_inertial.yaml", "zed2i_live_stereo_inertial", "HD1080", 30),
            ("stereo_inertial", "zed2i_SN30889677_HD_inertial.yaml", "zed2i_live_stereo_inertial", "HD2K", 15),
        )
        for mode, yaml_name, node_name, res, fps in cases:
            with self.subTest(mode=mode, res=res, fps=fps):
                cfg_dir = self.workspace / f"cfg_{mode}_{res}"
                cfg_dir.mkdir()
                traj_out = cfg_dir / "traj"
                csv_out = cfg_dir / "csv"
                traj_out.mkdir()
                csv_out.mkdir()
                folder = "Stereo" if mode == "stereo" else "Stereo-Inertial"
                source_yaml = self.workspace / "src/orb_slam3_ros/config" / folder / yaml_name
                original_bytes = source_yaml.read_bytes()

                settings = S5Settings(
                    mode=mode,
                    settings_yaml=yaml_name,
                    camera_resolution=res,
                    camera_fps=fps,
                    use_official_calib=True,
                )
                launch_path = write_s5_launch(self.workspace, cfg_dir, traj_out, csv_out, settings)
                root = ET.parse(launch_path).getroot()
                slam_node = root.find(f"node[@name='{node_name}']")
                params = {p.get("name"): p.get("value") for p in slam_node.findall("param")}
                self.assertEqual(params["camera_resolution"], res)
                self.assertEqual(params["camera_fps"], str(fps))

                out_yaml = Path(params["settings_file"])
                self.assertEqual(out_yaml.parent.resolve(), cfg_dir.resolve())
                self.assertTrue(out_yaml.read_text(encoding="utf-8").startswith("%YAML:1.0"))
                # Source config must remain untouched
                self.assertEqual(source_yaml.read_bytes(), original_bytes)

                # OpenCV FileStorage must cleanly parse every scalar and !!opencv-matrix block
                fs = cv2.FileStorage(str(out_yaml), cv2.FILE_STORAGE_READ)
                self.assertTrue(fs.isOpened())
                try:
                    preset = ZED2I_SN30889677_CALIB[res]
                    self.assertEqual(int(fs.getNode("Camera.width").real()), preset["width"])
                    self.assertEqual(int(fs.getNode("Camera.height").real()), preset["height"])
                    self.assertEqual(int(fs.getNode("Camera.fps").real()), fps)
                    if mode == "stereo":
                        self.assertAlmostEqual(fs.getNode("Camera.fx").real(), preset["fx"], places=4)
                        self.assertAlmostEqual(fs.getNode("Camera.fy").real(), preset["fy"], places=4)
                        self.assertAlmostEqual(fs.getNode("Camera.cx").real(), preset["cx"], places=4)
                        self.assertAlmostEqual(fs.getNode("Camera.cy").real(), preset["cy"], places=4)
                        self.assertAlmostEqual(fs.getNode("Camera.bf").real(), preset["bf"], places=4)
                    else:
                        for cam in ("Camera1", "Camera2"):
                            self.assertAlmostEqual(fs.getNode(f"{cam}.fx").real(), preset["fx"], places=4)
                            self.assertAlmostEqual(fs.getNode(f"{cam}.fy").real(), preset["fy"], places=4)
                            self.assertAlmostEqual(fs.getNode(f"{cam}.cx").real(), preset["cx"], places=4)
                            self.assertAlmostEqual(fs.getNode(f"{cam}.cy").real(), preset["cy"], places=4)
                        t_c1_c2 = fs.getNode("Stereo.T_c1_c2").mat()
                        t_b_c1 = fs.getNode("IMU.T_b_c1").mat()
                        self.assertEqual(t_c1_c2.shape, (4, 4))
                        self.assertEqual(t_b_c1.shape, (4, 4))
                        self.assertAlmostEqual(float(t_c1_c2[0, 3]), -0.119809, places=5)
                finally:
                    fs.release()

        # When use_official_calib=False, keep template fx/fy while still syncing width/height/fps
        base = self.workspace / "src/orb_slam3_ros/config/Stereo/zed2i_SN30889677_HD.yaml"
        out_custom = self.workspace / "custom.yaml"
        write_s5_settings_yaml(
            base, out_custom,
            S5Settings(
                mode="stereo",
                settings_yaml="zed2i_SN30889677_HD.yaml",
                camera_resolution="VGA",
                camera_fps=60,
                use_official_calib=False,
            ),
        )
        fs = cv2.FileStorage(str(out_custom), cv2.FILE_STORAGE_READ)
        try:
            self.assertEqual(int(fs.getNode("Camera.width").real()), 672)
            self.assertEqual(int(fs.getNode("Camera.height").real()), 376)
            self.assertEqual(int(fs.getNode("Camera.fps").real()), 60)
            self.assertAlmostEqual(fs.getNode("Camera.fx").real(), 955.59, places=4)
        finally:
            fs.release()

    def test_vision_probe_argv_and_jpeg_encoding(self):
        import numpy as np

        p_frame, c_frame, topics, p_topic, p_out = _parse_argv([
            "world", "camera", "/t1", "/t2",
            "--preview-topic", "/zed2i_live_stereo/tracking_image",
            "--preview-out", "/tmp/preview.jpg",
        ])
        self.assertEqual((p_frame, c_frame, topics), ("world", "camera", ["/t1", "/t2"]))
        self.assertEqual(p_topic, "/zed2i_live_stereo/tracking_image")
        self.assertEqual(p_out, "/tmp/preview.jpg")

        _, _, t2, pt2, po2, track2 = _parse_cli(["world", "camera", "/t1", "--no-trajectory"])
        self.assertEqual(t2, ["/t1"])
        self.assertIsNone(pt2)
        self.assertIsNone(po2)
        self.assertFalse(track2)

        _, _, t3, pt3, po3, track3, fb3 = _parse_cli_options([
            "-", "-", "/vins_estimator/odometry",
            "--preview-topic", "/vins_estimator/image_track",
            "--preview-fallback-topic", "/zed2i/zed_node/left/image_rect_color",
            "--preview-out", "/tmp/vins.jpg",
        ])
        self.assertEqual(t3, ["/vins_estimator/odometry"])
        self.assertEqual(pt3, "/vins_estimator/image_track")
        self.assertEqual(fb3, "/zed2i/zed_node/left/image_rect_color")
        self.assertEqual(po3, "/tmp/vins.jpg")
        self.assertTrue(track3)

        frame = np.zeros((720, 1280, 3), dtype=np.uint8)
        frame[:, :, 1] = 180
        msg = SimpleNamespace(encoding="bgr8", height=720, width=1280, data=frame.tobytes())
        jpg = _encode_image_jpeg(msg, max_width=640)
        self.assertIsNotNone(jpg)
        self.assertTrue(jpg.startswith(b"\xff\xd8"))

    def test_s5_orb_n_features_bounds_and_yaml_override(self):
        import cv2

        self.assertEqual(S5Settings().orb_n_features, 2800)
        self.assertEqual(S5Settings(orb_n_features=500).orb_n_features, 500)
        self.assertEqual(S5Settings(orb_n_features=8000).orb_n_features, 8000)
        for bad in (499, 8001, 0, -100):
            with self.assertRaises(ValidationError):
                S5Settings(orb_n_features=bad)

        for mode, folder, yaml_name, use_off, n_feat in (
            ("stereo", "Stereo", "zed2i_SN30889677_HD.yaml", True, 4200),
            ("stereo", "Stereo", "zed2i_SN30889677_HD.yaml", False, 1800),
            ("stereo_inertial", "Stereo-Inertial", "zed2i_SN30889677_HD_inertial.yaml", True, 5000),
        ):
            with self.subTest(mode=mode, use_off=use_off, n_feat=n_feat):
                base = self.workspace / "src/orb_slam3_ros/config" / folder / yaml_name
                out = self.workspace / f"orb_{mode}_{n_feat}.yaml"
                write_s5_settings_yaml(
                    base, out,
                    S5Settings(
                        mode=mode,
                        settings_yaml=yaml_name,
                        use_official_calib=use_off,
                        orb_n_features=n_feat,
                    ),
                )
                fs = cv2.FileStorage(str(out), cv2.FILE_STORAGE_READ)
                self.assertTrue(fs.isOpened())
                try:
                    self.assertEqual(int(fs.getNode("ORBextractor.nFeatures").real()), n_feat)
                finally:
                    fs.release()

    def test_s6_pure_stereo_mode_topics_command_and_preview_api(self):
        with tempfile.TemporaryDirectory(prefix="vision-s6-stereo-") as tmp:
            ws = Path(tmp)
            vins_dir = ws / "src/VINS-Fusion/config/zed2i_live"
            vins_dir.mkdir(parents=True)
            (vins_dir / "run_live.py").write_text("#!/usr/bin/env python3\n", encoding="utf-8")
            (vins_dir / "zed2i_live_stereo_config.yaml").write_text("%YAML:1.0\n", encoding="utf-8")
            (vins_dir / "zed2i_live_stereo_imu_config.yaml").write_text("%YAML:1.0\n", encoding="utf-8")
            (ws / "data/logs/console/s6_stereo_live").mkdir(parents=True)

            rt = VisionRuntime(ws)
            s6_stereo = S6Settings(mode="stereo", camera_name="zed2i", loop_closure=True)
            cmd = rt.s6_command(s6_stereo, ws / "vins_out")
            self.assertIn("--mode", cmd)
            self.assertEqual(cmd[cmd.index("--mode") + 1], "stereo")
            self.assertIn("--loop", cmd)

            vision = VisionSession(rt, _load_yaml_profiles("s[56]_*.yaml"))
            vision.active_scenario = "s6"
            vision.s6_settings = s6_stereo
            topics_stereo = vision.topic_names()
            self.assertIn("/zed2i/zed_node/left/image_rect_color", topics_stereo)
            self.assertIn("/vins_estimator/odometry", topics_stereo)
            self.assertIn("/vins_estimator/image_track", topics_stereo)
            self.assertNotIn("/zed2i/zed_node/imu/data", topics_stereo)
            self.assertNotIn("/vins_estimator/imu_propagate", topics_stereo)

            vision.s6_settings = S6Settings(mode="stereo_imu")
            topics_imu = vision.topic_names()
            self.assertIn("/zed2i/zed_node/imu/data", topics_imu)
            self.assertIn("/vins_estimator/imu_propagate", topics_imu)
            self.assertIn("/vins_estimator/image_track", topics_imu)

            # Verify /api/v1/vision/preview serves JPEG for S6
            s3 = Session(OfflineRuntime(ws, "normal"), load_profile())
            app = create_app(session=s3, vision=vision, pin="s6-test-pin")
            headers = {"Host": "127.0.0.1:8443", "Origin": "http://127.0.0.1:8443"}
            client = TestClient(app, base_url="http://127.0.0.1:8443")
            self.assertEqual(client.post("/api/v1/auth/login", json={"pin": "s6-test-pin"}, headers=headers).status_code, 200)

            vision.active_scenario = "s6"
            vision.phase = "RUNNING"
            vision.run_id = "s6_stereo_live"
            vision.log_directory = ws / "data/logs/console/s6_stereo_live"
            vision.preview_path = vision.log_directory / "vins_preview.jpg"
            vision.preview_path.write_bytes(b"\xff\xd8\xff\xe0VINSJPG\xff\xd9")
            vision.s6_settings = s6_stereo
            vision.report = {
                "topics": {},
                "tf": False,
                "pose": {"x": 0.8, "y": 0.2, "z": -0.05, "roll_deg": 0.0, "pitch_deg": 0.0, "yaw_deg": 12.0},
                "trajectory": {"points": [[0.0, 0.0, 0.0], [0.8, 0.2, -0.05]], "distance_m": 0.83, "count": 15},
                "preview_seq": 4,
            }
            vision.report_at = time.monotonic()

            pv = client.get("/api/v1/vision/preview", headers=headers)
            self.assertEqual(pv.status_code, 200)
            self.assertEqual(pv.headers["content-type"], "image/jpeg")
            snap = client.get("/api/v1/vision/session", headers=headers).json()
            self.assertEqual(snap["scenario"], "s6")
            self.assertEqual(snap["settings"]["mode"], "stereo")
            self.assertTrue(snap["has_preview"])
            self.assertEqual(snap["preview_seq"], 4)
            self.assertEqual(snap["pose"]["x"], 0.8)


    def test_s5_live_preview_and_trajectory_disable_flags(self):
        from tests.test_vision_s5_cwd import FakeS5Runtime

        rt = FakeS5Runtime(self.workspace, write_poses=True, actual_sn=30889677)
        profiles = {
            "s5": {
                "default_output_dir": "data/trajectories/orbslam3",
                "allowed_output_roots": ["data"],
                "minimum_free_bytes": 0,
                "startup_timeout": 5,
            },
        }
        session = VisionSession(rt, profiles)
        session.start_s5(S5Settings(
            mode="stereo",
            settings_yaml="zed2i_SN30889677_HD.yaml",
            enable_live_preview=False,
            enable_live_trajectory=False,
        ))
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            snap = session.snapshot()
            if snap["phase"] == "RUNNING":
                break
            time.sleep(0.05)
        snap = session.snapshot()
        self.assertEqual(snap["phase"], "RUNNING")
        self.assertFalse(snap["has_preview"])
        self.assertEqual(snap["preview_seq"], 0)
        self.assertIsNone(snap["pose"])
        self.assertEqual(snap["trajectory"], {"points": [], "distance_m": 0.0, "count": 0})
        self.assertIsNone(session.preview_image_path())

        probe_cmds = [cmd for cmd, _, _ in rt.spawn_records if len(cmd) >= 2 and cmd[1].endswith("vision_probe.py")]
        self.assertEqual(len(probe_cmds), 1)
        self.assertNotIn("--preview-topic", probe_cmds[0])
        self.assertNotIn("--preview-out", probe_cmds[0])
        self.assertIn("--no-trajectory", probe_cmds[0])

        session.stop(defer_save=False)
        session.wait_until_finished(timeout=10)


class VisionS5ChassisAndApiTests(unittest.TestCase):
    def _login(self, client: TestClient, headers: dict, pin: str = "s5-test-pin"):
        resp = client.post("/api/v1/auth/login", json={"pin": pin}, headers=headers)
        self.assertEqual(resp.status_code, 200, resp.text)

    def test_preview_endpoint_and_s5_scout_teleop_and_security_gates(self):
        with tempfile.TemporaryDirectory(prefix="vision-s5-api-") as tmp:
            ws = Path(tmp)
            (ws / "data/logs/console/s5_live_run").mkdir(parents=True)
            guard = ws / "guard"
            output = ws / "output"
            env = dict(
                os.environ,
                CONSOLE_SCOUT_STATIC_WINDOW="1",
                CONSOLE_SCOUT_MOTION_WINDOW="1",
                CONSOLE_SCOUT_REMOTE_MOTION="1",
            )
            with subprocess.Popen(
                [sys.executable, "-c", WORKER_HARNESS, str(guard), str(output),
                 str(os.getpid()), "0.35", "0.80", "1"],
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            ) as worker:
                summary = _wait_ready_summary(worker, guard)
                with patch.dict(os.environ, env, clear=False):
                    vision = VisionSession(VisionRuntime(ws), _load_yaml_profiles("s[56]_*.yaml"))
                    s3 = Session(OfflineRuntime(ws, "normal"), load_profile())
                    lan_policy = LanSecurityPolicy(
                        mode="lan",
                        allowed_hosts=["127.0.0.1", "192.168.1.170"],
                        trusted_cidrs=["127.0.0.0/8", "192.168.1.0/24"],
                        require_https_lan=True,
                        allow_testclient=True,
                    )
                    app = create_app(session=s3, vision=vision, lan_policy=lan_policy, pin="s5-test-pin")

                    local_headers = {"Host": "127.0.0.1:8443", "Origin": "https://127.0.0.1:8443"}
                    lan_headers = {
                        "Host": "192.168.1.170:8443",
                        "Origin": "https://192.168.1.170:8443",
                    }
                    # Base URL https so LAN policy treats requests as encrypted
                    client = TestClient(app, base_url="https://127.0.0.1:8443")

                    # Unauthenticated preview is rejected
                    self.assertEqual(client.get("/api/v1/vision/preview", headers=local_headers).status_code, 401)
                    self._login(client, local_headers)

                    # Scenarios expose official resolution presets & chassis windows
                    sc = client.get("/api/v1/vision/scenarios", headers=local_headers).json()
                    self.assertIn("VGA", sc["resolution_presets"])
                    self.assertEqual(sc["resolution_presets"]["HD2K"]["fps_options"], [15])
                    self.assertTrue(sc["drive_window"])
                    self.assertTrue(sc["motion_window"])

                    # Empty preview returns 204
                    self.assertEqual(client.get("/api/v1/vision/preview", headers=local_headers).status_code, 204)

                    # Attach active S5 + Scout mock state
                    done = threading.Event()
                    t = threading.Thread(target=done.wait, daemon=True)
                    t.start()
                    try:
                        vision.worker = t
                        vision.active_scenario = "s5"
                        vision.phase = "RUNNING"
                        vision.run_id = "s5_live_run"
                        vision.log_directory = ws / "data/logs/console/s5_live_run"
                        vision.preview_path = vision.log_directory / "tracking_preview.jpg"
                        vision.preview_path.write_bytes(b"\xff\xd8\xff\xe0MOCKJPEG\xff\xd9")
                        vision.s5_settings = S5Settings(
                            camera_resolution="VGA",
                            camera_fps=60,
                            use_scout=True,
                            confirm_drive=True,
                            enable_motion=True,
                        )
                        vision.ipc_dir = ws
                        vision.safety = summary
                        vision.safety_at = time.monotonic()
                        vision.can_protocol = "v2"
                        vision.report = {
                            "topics": {},
                            "tf": True,
                            "pose": {"x": 1.2, "y": -0.3, "z": 0.05, "roll_deg": 0.0, "pitch_deg": 0.0, "yaw_deg": 15.0},
                            "trajectory": {"points": [[0.0, 0.0, 0.0], [1.2, -0.3, 0.05]], "distance_m": 1.24, "count": 42},
                            "preview_seq": 7,
                        }
                        vision.report_at = time.monotonic()

                        # Preview returns 200 image/jpeg
                        pv = client.get("/api/v1/vision/preview", headers=local_headers)
                        self.assertEqual(pv.status_code, 200)
                        self.assertEqual(pv.headers["content-type"], "image/jpeg")
                        self.assertTrue(pv.content.startswith(b"\xff\xd8"))

                        # Session snapshot includes pose, trajectory, preview_seq, use_scout
                        snap = client.get("/api/v1/vision/session", headers=local_headers).json()
                        self.assertEqual(snap["preview_seq"], 7)
                        self.assertTrue(snap["has_preview"])
                        self.assertTrue(snap["use_scout"])
                        self.assertEqual(snap["pose"]["x"], 1.2)
                        self.assertEqual(snap["trajectory"]["count"], 42)

                        # Overview reports S5 has_chassis & motion_allowed
                        ov = client.get("/api/v1/overview", headers=local_headers).json()
                        self.assertEqual(ov["active"]["scenario"], "s5")
                        self.assertTrue(ov["active"]["has_chassis"])
                        self.assertTrue(ov["active"]["motion_allowed"])

                        # Teleop via /api/v1/vision/teleop and /api/v1/chassis/teleop
                        acq = client.post(
                            "/api/v1/vision/teleop",
                            json={"action": "acquire", "run_id": "s5_live_run"},
                            headers=local_headers,
                        )
                        self.assertEqual(acq.status_code, 200, acq.text)
                        lease = acq.json()["lease"]
                        challenge = acq.json()["challenge"]

                        drv = client.post(
                            "/api/v1/chassis/teleop",
                            json={
                                "action": "drive", "run_id": "s5_live_run",
                                "lease": lease, "challenge": challenge,
                                "deadman": True, "linear": 0.2, "angular": 0.0,
                            },
                            headers=local_headers,
                        )
                        self.assertEqual(drv.status_code, 200, drv.text)
                        time.sleep(0.12)

                        rel = client.post(
                            "/api/v1/vision/teleop",
                            json={"action": "release", "run_id": "s5_live_run", "lease": lease},
                            headers=local_headers,
                        )
                        self.assertEqual(rel.status_code, 200, rel.text)

                        # Global estop latches S5
                        es = client.post("/api/v1/estop", headers=local_headers)
                        self.assertEqual(es.status_code, 200)
                        self.assertIn("s5", es.json()["latched_scenarios"])

                        # Reset estop is forbidden from LAN, allowed on local loopback
                        lan_client = TestClient(app, base_url="https://192.168.1.170:8443")
                        with patch.object(
                            lan_policy,
                            "_resolve_peer_and_scheme",
                            return_value=(ipaddress.ip_address("192.168.1.55"), False, "https"),
                        ):
                            self._login(lan_client, lan_headers)
                            lan_reset = lan_client.post(
                                "/api/v1/vision/control",
                                json={"action": "reset", "run_id": "s5_live_run"},
                                headers=lan_headers,
                            )
                            self.assertEqual(lan_reset.status_code, 403)

                        local_reset = client.post(
                            "/api/v1/vision/control",
                            json={"action": "reset", "run_id": "s5_live_run"},
                            headers=local_headers,
                        )
                        self.assertEqual(local_reset.status_code, 200)
                    finally:
                        done.set()
                        vision.worker = None
                        worker.kill()
                        worker.wait(timeout=3)

                    samples = [json.loads(line) for line in output.read_text(encoding="utf-8").splitlines() if line]
                    self.assertIn([0.2, 0.0], samples)
                    self.assertEqual(samples[-1], [0.0, 0.0])

    def test_s5_scout_start_blocked_on_lan_without_remote_motion_flag(self):
        with tempfile.TemporaryDirectory(prefix="vision-s5-lan-") as tmp:
            ws = Path(tmp)
            env = dict(os.environ, CONSOLE_SCOUT_STATIC_WINDOW="1", CONSOLE_SCOUT_MOTION_WINDOW="1")
            env.pop("CONSOLE_SCOUT_REMOTE_MOTION", None)
            with patch.dict(os.environ, env, clear=True):
                vision = VisionSession(VisionRuntime(ws), _load_yaml_profiles("s[56]_*.yaml"))
                s3 = Session(OfflineRuntime(ws, "normal"), load_profile())
                lan_policy = LanSecurityPolicy(
                    mode="lan",
                    allowed_hosts=["127.0.0.1", "192.168.1.170"],
                    trusted_cidrs=["127.0.0.0/8", "192.168.1.0/24"],
                    require_https_lan=True,
                    allow_testclient=False,
                )
                app = create_app(session=s3, vision=vision, lan_policy=lan_policy, pin="s5-test-pin")
                lan_headers = {
                    "Host": "192.168.1.170:8443",
                    "Origin": "https://192.168.1.170:8443",
                }
                client = TestClient(app, base_url="https://192.168.1.170:8443")
                with patch.object(
                    lan_policy,
                    "_resolve_peer_and_scheme",
                    return_value=(ipaddress.ip_address("192.168.1.88"), False, "https"),
                ):
                    self._login(client, lan_headers)
                    resp = client.post(
                        "/api/v1/vision/s5/start",
                        json={"use_scout": True, "confirm_drive": True},
                        headers=lan_headers,
                    )
                    self.assertEqual(resp.status_code, 403)


if __name__ == "__main__":
    unittest.main()
