"""Isolated unit & API verification for V2.0 (#10/#11) and Multi-SLAM + LAN HTTPS (#12/#13)."""
import json
import os
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import time
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch

import yaml
from fastapi.testclient import TestClient

from app.assets import binary_pcd_points
from app.bag_recorder import BagRecorder, BagRuntime, BagStartRequest
from app.config import CONSOLE, OutputSettings, load_profile
from app.fast_livo import (
    FastLivoRuntime, FastLivoSession, S7Settings,
    archive_livo_run, preserve_livo_previous, recent_livo_archives, write_livo_configs,
)
from app.fast_livo_probe import LivoProbeTracker, livo_publishers
from app.lan_security import LanSecurityError, LanSecurityPolicy
from app.main import create_app
from app.nav_slam import S2Settings, S4Settings, _prepare_output_target, scan_2d_maps, write_s2_configs, write_s4_configs
from app.process_takeover import TakeoverRequest, TakeoverTarget, list_external_conflicts, takeover_external_conflicts
from app.session import Session
from app.slam_registry import ProjectRegistry
from app.vision import S5Settings, S6Settings, VisionRuntime, preserve_orbslam_strays, publish_vision_archive, write_s5_launch
from tests.test_s3 import OfflineRuntime


def write_binary_pcd(path: Path, points):
    header = (
        f"VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(points)}\nDATA binary\n"
    ).encode("ascii")
    payload = b"".join(struct.pack("<fff", *pt) for pt in points)
    path.write_bytes(header + payload)


def _populate_mock_workspace(ws: Path):
    """Create minimal package files in a temp workspace so launch/config generators work offline."""
    # S3 FAST-LIO2
    (ws / "src/FAST_LIO/PCD").mkdir(parents=True, exist_ok=True)
    (ws / "src/FAST_LIO/Log").mkdir(parents=True, exist_ok=True)
    (ws / "src/FAST_LIO/launch").mkdir(parents=True, exist_ok=True)
    (ws / "src/FAST_LIO/config").mkdir(parents=True, exist_ok=True)
    (ws / "scripts").mkdir(parents=True, exist_ok=True)
    (ws / "src/FAST_LIO/launch/mapping_helios16.launch").write_text("<launch/>", encoding="utf-8")
    (ws / "scripts/helios_to_fastlio.py").write_text("#!/usr/bin/env python3\n", encoding="utf-8")
    (ws / "src/FAST_LIO/config/helios16_hi12h3.yaml").write_text("common: {}\n", encoding="utf-8")

    # S7 FAST-LIVO2
    livo = ws / "src/FAST-LIVO2"
    (livo / "Log/pcd").mkdir(parents=True, exist_ok=True)
    (livo / "Log/result").mkdir(parents=True, exist_ok=True)
    (livo / "config").mkdir(parents=True, exist_ok=True)
    (livo / "launch").mkdir(parents=True, exist_ok=True)
    (livo / "rviz_cfg").mkdir(parents=True, exist_ok=True)
    (ws / "devel/lib/fast_livo").mkdir(parents=True, exist_ok=True)
    (ws / "devel/lib/fast_livo/fastlivo_mapping").write_text("", encoding="utf-8")
    shutil.copyfile(
        CONSOLE.parent / "src/FAST-LIVO2/launch/mapping_helios16_hi12h3.launch",
        livo / "launch/mapping_helios16_hi12h3.launch",
    )
    shutil.copyfile(
        CONSOLE.parent / "src/FAST-LIVO2/config/helios16_hi12h3_lio.yaml",
        livo / "config/helios16_hi12h3_lio.yaml",
    )
    shutil.copyfile(
        CONSOLE.parent / "src/FAST-LIVO2/config/camera_zed2i_rectified.yaml",
        livo / "config/camera_zed2i_rectified.yaml",
    )
    shutil.copyfile(
        CONSOLE.parent / "src/FAST-LIVO2/config/rslidar_helios16.yaml",
        livo / "config/rslidar_helios16.yaml",
    )
    (livo / "launch/bringup_helios16_hi12h3.launch").write_text("<launch/>", encoding="utf-8")
    (livo / "config/helios16_hi12h3_zed2i.yaml").write_text("common: {}\n", encoding="utf-8")

    # S2 & S4 & S1
    (ws / "launch").mkdir(parents=True, exist_ok=True)
    shutil.copyfile(CONSOLE.parent / "launch/scout_mini_hi12h3_ekf.launch", ws / "launch/scout_mini_hi12h3_ekf.launch")
    (ws / "launch/scout_mini_rshelios_slam.launch").write_text("<launch/>", encoding="utf-8")
    carto_cfg = ws / "src/cartographer_ros/src/cartographer_ros/cartographer_ros/configuration_files"
    carto_cfg.mkdir(parents=True, exist_ok=True)
    (carto_cfg / "rs_helios_16p_2d.lua").write_text("return {}\n", encoding="utf-8")
    nav_pkg = ws / "src/scout_ros/scout_navigation"
    (nav_pkg / "launch").mkdir(parents=True, exist_ok=True)
    (nav_pkg / "config").mkdir(parents=True, exist_ok=True)
    shutil.copyfile(
        CONSOLE.parent / "src/scout_ros/scout_navigation/launch/simple_navigation.launch",
        nav_pkg / "launch/simple_navigation.launch",
    )
    (nav_pkg / "config/dwa_local_planner_params.yaml").write_text("DWAPlannerROS: {}\n", encoding="utf-8")

    # S5 & S6
    orb = ws / "src/orb_slam3_ros"
    (orb / "launch").mkdir(parents=True, exist_ok=True)
    (orb / "config/Stereo").mkdir(parents=True, exist_ok=True)
    (orb / "config/Stereo-Inertial").mkdir(parents=True, exist_ok=True)
    (orb / "orb_slam3/Vocabulary").mkdir(parents=True, exist_ok=True)
    (orb / "orb_slam3/Vocabulary/ORBvoc.txt.bin").write_bytes(b"VOC")
    shutil.copyfile(
        CONSOLE.parent / "src/orb_slam3_ros/launch/zed2i_live_stereo.launch",
        orb / "launch/zed2i_live_stereo.launch",
    )
    shutil.copyfile(
        CONSOLE.parent / "src/orb_slam3_ros/launch/zed2i_live_stereo_inertial.launch",
        orb / "launch/zed2i_live_stereo_inertial.launch",
    )
    (orb / "config/Stereo/zed2i_SN30889677_HD.yaml").write_text("%YAML:1.0\n", encoding="utf-8")
    (orb / "config/Stereo-Inertial/zed2i_SN30889677_HD_inertial.yaml").write_text("%YAML:1.0\n", encoding="utf-8")

    vins = ws / "src/VINS-Fusion/config/zed2i_live"
    vins.mkdir(parents=True, exist_ok=True)
    (vins / "run_live.py").write_text("#!/usr/bin/env python3\n", encoding="utf-8")
    (vins / "zed2i_live_stereo_imu_config.yaml").write_text("%YAML:1.0\n", encoding="utf-8")
    (ws / "data").mkdir(parents=True, exist_ok=True)


class FakeLivoRuntime(FastLivoRuntime):
    def __init__(self, workspace: Path, mode: str = "normal"):
        super().__init__(workspace, minimum_free_bytes=0)
        self.mode = mode
        self._master = False
        self.master_child = None

    def preflight(self, settings: S7Settings):
        return True, "FAST-LIVO2 模拟预检通过"

    def master_online(self):
        return self._master

    def master_command(self):
        self._master = True
        self.master_stub = [
            sys.executable, "-c",
            "import signal,sys,time; from pathlib import Path; "
            "signal.signal(signal.SIGINT, lambda *_: exit(0)); Path(sys.argv[1]).touch(); time.sleep(30)",
        ]
        return self.master_stub

    def spawn(self, command, settings, log_directory):
        if command is self.master_stub:
            self.master_marker = log_directory / "master.ready"
            self.master_child = super().spawn([*command, str(self.master_marker)], settings, log_directory)
            return self.master_child
        return super().spawn(command, settings, log_directory)

    def master_pid(self):
        return self.master_child.pid if self.master_marker.exists() else None

    def livo_stage_commands(self, settings: S7Settings, cfg_dir: Path) -> dict:
        self.mapping_marker = cfg_dir / "mapping.ready"
        self.mapping_gate = cfg_dir / "mapping.release"
        self.report_override = cfg_dir / "mapping.external"
        reports = {
            "/rslidar_points": str(cfg_dir / "lidar.ready"),
            "/imu/data": str(cfg_dir / "imu.ready"),
            "/fast_livo2/odometry": str(self.mapping_marker),
            "/fast_livo2/cloud_registered": str(self.mapping_marker),
        }
        probe_code = f"""
import json, signal, time
from pathlib import Path
signal.signal(signal.SIGINT, lambda *_: exit(0))
paths = {reports!r}
publishers = {livo_publishers(cfg_dir.parent.name)!r}
override = Path({str(self.report_override)!r})
for _ in range(600):
    topics = {{}}
    for topic, path in paths.items():
        marker = Path(path)
        if topic.startswith('/fast_livo2/') and override.exists():
            marker = override
        try:
            pid, starttime, sampled_at = json.loads(marker.read_text())
        except FileNotFoundError:
            continue
        topics[topic] = dict(hz=30, age=0, count=3, ready=True, seq=3,
                             publisher=publishers[topic], publisher_pid=pid,
                             publisher_starttime=starttime, first_sample_at=sampled_at,
                             last_sample_at=sampled_at if marker == override else time.monotonic())
    odom = topics.get('/fast_livo2/odometry', {{}})
    print(json.dumps(dict(run_id={cfg_dir.parent.name!r}, topics=topics, tf=bool(odom), tf_seq=1,
                          tf_publisher=odom.get('publisher'),
                          tf_publisher_pid=odom.get('publisher_pid'),
                          tf_publisher_starttime=odom.get('publisher_starttime'),
                          tf_sample_at=odom.get('last_sample_at'))), flush=True)
    time.sleep(0.05)
"""

        def ready_marker(stage):
            return (
                "import json, os\n"
                "from pathlib import Path\n"
                f"marker = Path({str(cfg_dir / (stage + '.ready'))!r})\n"
                "starttime = int(Path('/proc/self/stat').read_text().rsplit(')', 1)[1].split()[19])\n"
                "marker.with_suffix('.tmp').write_text(json.dumps([os.getpid(), starttime, time.monotonic()]))\n"
                "marker.with_suffix('.tmp').replace(marker)\n"
            )
        pcd_path = self.workspace / "src/FAST-LIVO2/Log/pcd/all_raw_points.pcd"
        poses_path = self.workspace / "src/FAST-LIVO2/Log/pcd/lidar_poses.txt"
        evo_dir = self.workspace / "src/FAST-LIVO2/Log/result"
        params = yaml.safe_load((cfg_dir / "livo_params.yaml").read_text(encoding="utf-8"))
        seq_name = params["evo"]["seq_name"]
        save_pcd = bool(params["pcd_save"]["pcd_save_en"])
        save_pose = bool(params["evo"]["pose_output_en"])

        if self.mode == "reflux":
            mapping_code = (
                "import os,shutil,signal,sys,time\n"
                "from pathlib import Path\n"
                f"ws = Path({str(self.workspace)!r})\n"
                "def stop(*_):\n"
                "    prev = next((ws / 'data/maps/fast_livo2').glob('*_before_start/all_raw_points.pcd'))\n"
                f"    shutil.copyfile(prev, {str(pcd_path)!r})\n"
                "    raise SystemExit(0)\n"
                "signal.signal(signal.SIGINT, stop)\n"
            )
        else:
            mapping_code = (
                "import signal,struct,time\n"
                "from pathlib import Path\n"
                "def stop(*_):\n"
                f"    if {save_pcd!r}:\n"
                "        header = 'VERSION .7\\nFIELDS x y z\\nSIZE 4 4 4\\nTYPE F F F\\nCOUNT 1 1 1\\nWIDTH 2\\nHEIGHT 1\\nVIEWPOINT 0 0 0 1 0 0 0\\nPOINTS 2\\nDATA binary\\n'.encode('ascii')\n"
                f"        Path({str(pcd_path)!r}).write_bytes(header + struct.pack('<fff', 1.0, 2.0, 3.0) + struct.pack('<fff', 4.0, 5.0, 6.0))\n"
                f"        Path({str(poses_path)!r}).write_text('0.0 1 2 3 0 0 0 1\\n', encoding='utf-8')\n"
                f"    if {save_pose!r}:\n"
                f"        Path({str(evo_dir / (seq_name + '.txt'))!r}).write_text('100.0 0 0 0 0 0 0 1\\n', encoding='utf-8')\n"
                "    raise SystemExit(0)\n"
                "signal.signal(signal.SIGINT, stop)\n"
            )
        if self.mode == "delayed":
            mapping_code = ("import time\nfrom pathlib import Path\n"
                            f"while not Path({str(self.mapping_gate)!r}).exists(): time.sleep(0.01)\n"
                            + mapping_code)
        sleeper = "import signal,time\nsignal.signal(signal.SIGINT, lambda *_: exit(0))\n"
        return {
            "probe": [sys.executable, "-c", probe_code],
            "lidar": [sys.executable, "-c", sleeper + ready_marker("lidar") + "time.sleep(30)"],
            "imu": [sys.executable, "-c", sleeper + ready_marker("imu") + "time.sleep(30)"],
            "mapping": [sys.executable, "-c", mapping_code + ready_marker("mapping") + "time.sleep(30)"],
        }


class LanSecurityAndPrivilegeTests(unittest.TestCase):
    def test_lan_policy_origin_host_subnet_and_proxy_anti_spoofing(self):
        policy = LanSecurityPolicy(
            mode="lan",
            allowed_hosts=["127.0.0.1", "192.168.1.114"],
            trusted_cidrs=["127.0.0.0/8", "192.168.1.0/24"],
            trusted_proxies=["127.0.0.1"],
            require_https_lan=True,
            allow_testclient=False,
        )
        # Valid LAN HTTPS request through trusted local proxy
        enc, is_local = policy.verify_request_details(
            {
                "host": "192.168.1.114:8443",
                "origin": "https://192.168.1.114:8443",
                "x-forwarded-for": "192.168.1.50",
                "x-forwarded-proto": "https",
            },
            "127.0.0.1",
            "http",
            "POST",
        )
        self.assertTrue(enc)
        self.assertFalse(is_local)

        # Reject plain HTTP from LAN
        with self.assertRaisesRegex(LanSecurityError, "HTTPS"):
            policy.verify_request_details(
                {"host": "192.168.1.114:8443", "origin": "http://192.168.1.114:8443"},
                "192.168.1.50",
                "http",
                "POST",
            )

        # Reject spoofed X-Forwarded-Proto / X-Forwarded-For from untrusted peer
        with self.assertRaisesRegex(LanSecurityError, "HTTPS"):
            policy.verify_request_details(
                {
                    "host": "192.168.1.114:8443",
                    "origin": "https://192.168.1.114:8443",
                    "x-forwarded-for": "127.0.0.1",
                    "x-forwarded-proto": "https",
                },
                "192.168.1.50",
                "http",
                "POST",
            )

        # Reject untrusted subnet
        with self.assertRaisesRegex(LanSecurityError, "网段"):
            policy.verify_request_details(
                {"host": "192.168.1.114:8443", "origin": "https://192.168.1.114:8443"},
                "10.8.0.9",
                "https",
                "GET",
            )

        # Reject mismatched port, scheme, Host, or missing Origin on LAN write/WSS
        for bad_headers in (
            {"host": "evil.example:8443", "origin": "https://evil.example:8443"},
            {"host": "192.168.1.114:8443", "origin": "https://192.168.1.114:9999"},
            {"host": "192.168.1.114:8443", "origin": "http://192.168.1.114:8443"},
            {"host": "192.168.1.114:8443"},
            {"host": "192.168.1.114:8443", "origin": "https://192.168.1.114:8443", "sec-fetch-site": "cross-site"},
        ):
            with self.assertRaises(LanSecurityError):
                policy.verify_request_details(bad_headers, "192.168.1.50", "https", "POST")

    def test_lan_phone_privileges_vs_local_only_gates(self):
        with tempfile.TemporaryDirectory() as tmp:
            ws = Path(tmp)
            _populate_mock_workspace(ws)
            policy = LanSecurityPolicy(
                mode="lan",
                allowed_hosts=["127.0.0.1", "192.168.1.114"],
                trusted_cidrs=["127.0.0.0/8", "192.168.1.0/24"],
                trusted_proxies=["127.0.0.1"],
                require_https_lan=True,
                allow_testclient=True,
            )
            s3 = Session(OfflineRuntime(ws, "normal"), load_profile())
            app = create_app(session=s3, pin="lan-pin-8888", lan_policy=policy)
            client = TestClient(app, base_url="http://127.0.0.1:8088")

            lan_headers = {
                "Host": "192.168.1.114:8443",
                "Origin": "https://192.168.1.114:8443",
                "X-Forwarded-For": "192.168.1.50",
                "X-Forwarded-Proto": "https",
            }
            # TestClient defaults client=('testclient', 50000); patch scope client to trusted proxy 127.0.0.1
            with patch.object(policy, "_resolve_peer_and_scheme", return_value=(
                __import__("ipaddress").ip_address("192.168.1.50"), False, "https"
            )):
                login = client.post("/api/v1/auth/login", json={"pin": "lan-pin-8888"}, headers=lan_headers)
                self.assertEqual(login.status_code, 200)
                self.assertFalse(login.json()["local_operator"])
                self.assertIn("secure", login.headers["set-cookie"].lower())
                token = login.cookies["s3_console_session"]
                cookies = {"s3_console_session": token}

                # Normal read & global software E-Stop ARE allowed from authenticated LAN phone
                ov = client.get("/api/v1/overview", headers={"Host": "192.168.1.114:8443"}, cookies=cookies)
                self.assertEqual(ov.status_code, 200)
                self.assertFalse(ov.json()["local_operator"])

                estop = client.post("/api/v1/estop", headers=lan_headers, cookies=cookies)
                self.assertEqual(estop.status_code, 200)

                # External process takeover, real Scout driver start, and E-Stop reset MUST be 403 on LAN
                r_take = client.post(
                    "/api/v1/conflicts/takeover",
                    json={"confirm": True, "targets": [{"pid": 99999, "start_time": 12345}]},
                    headers=lan_headers, cookies=cookies,
                )
                self.assertEqual(r_take.status_code, 403)

                r_s1 = client.post(
                    "/api/v1/hardware/start",
                    json={"scenario": "s1", "confirm_drive": True},
                    headers=lan_headers, cookies=cookies,
                )
                self.assertEqual(r_s1.status_code, 403)

                r_s0_scout = client.post(
                    "/api/v1/hardware/start",
                    json={"scenario": "s0", "modules": ["scout"], "confirm_drive": True},
                    headers=lan_headers, cookies=cookies,
                )
                self.assertEqual(r_s0_scout.status_code, 403)

                r_hw_reset = client.post(
                    "/api/v1/hardware/control",
                    json={"action": "reset", "run_id": "x"},
                    headers=lan_headers, cookies=cookies,
                )
                self.assertEqual(r_hw_reset.status_code, 403)

                r_s2_scout = client.post(
                    "/api/v1/nav_slam/s2/start",
                    json={"use_scout": True, "confirm_drive": True},
                    headers=lan_headers, cookies=cookies,
                )
                self.assertEqual(r_s2_scout.status_code, 403)

                r_s4 = client.post(
                    "/api/v1/nav_slam/s4/start",
                    json={"confirm_drive": True},
                    headers=lan_headers, cookies=cookies,
                )
                self.assertEqual(r_s4.status_code, 403)

                r_nav_reset = client.post(
                    "/api/v1/nav_slam/control",
                    json={"action": "reset", "run_id": "x"},
                    headers=lan_headers, cookies=cookies,
                )
                self.assertEqual(r_nav_reset.status_code, 403)

    def test_start_console_sh_rejects_unsafe_lan_bindings(self):
        script = CONSOLE / "start_console.sh"
        base_env = dict(os.environ, CONSOLE_PIN="safe-pin-123")
        for args, extra_env, expected_msg in (
            ([], {"CONSOLE_HOST": "0.0.0.0"}, "禁止监听通配地址"),
            (["--lan-interface", "eno1"], {}, "雷达直连专网接口 eno1"),
            ([], {"UVICORN_WORKERS": "2"}, "UVICORN_WORKERS=1"),
            ([], {"CONSOLE_HOST": "192.168.1.114"}, "TLS 证书与私钥"),
        ):
            res = subprocess.run(
                ["bash", str(script), *args],
                env=dict(base_env, **extra_env),
                capture_output=True, text=True, timeout=5,
            )
            self.assertNotEqual(res.returncode, 0)
            self.assertIn(expected_msg, res.stdout + res.stderr)


class MultiSlamRegistryAndFastLivoTests(unittest.TestCase):
    def test_s7_delayed_mapping_rejects_external_and_pre_stage_reports(self):
        def until(condition):
            deadline = time.monotonic() + 5
            while not condition():
                if time.monotonic() >= deadline:
                    self.fail(f"S7 条件未满足: {session.snapshot()}")
                time.sleep(0.02)

        with tempfile.TemporaryDirectory() as tmp:
            ws = Path(tmp)
            _populate_mock_workspace(ws)
            profile = yaml.safe_load((CONSOLE / "scenarios/s7_fastlivo2_lio.yaml").read_text())
            profile.update(startup_timeout=6, minimum_free_bytes=0)
            runtime = FakeLivoRuntime(ws, "delayed")
            session = FastLivoSession(runtime, profile, mapping_stop_timeout=5)
            session.start(S7Settings())
            topic = "/fast_livo2/odometry"

            def report_as(identity, sampled_at):
                override = runtime.report_override
                staged = override.with_suffix(".tmp")
                staged.write_text(json.dumps([*identity, sampled_at]))
                staged.replace(override)
                until(lambda: session.report.get("topics", {}).get(topic, {}).get("first_sample_at") == sampled_at)
                state = session.snapshot()
                self.assertEqual((state["phase"], state["step"]), ("STARTING", "mapping"))
                self.assertFalse(state["tf"])
                self.assertFalse(state["topics"][topic]["ready"])
                self.assertFalse(runtime.mapping_marker.exists())

            try:
                until(lambda: "mapping" in session.stage_meta)
                meta = session.stage_meta["mapping"]
                report_as(runtime.stage_identity(os.getpid()), time.monotonic())
                report_as((meta["pid"], meta["starttime"]), meta["spawned_at"] - 0.5)
                report_as((meta["pid"], meta["starttime"] - 1), time.monotonic())
                runtime.report_override.unlink()
                runtime.mapping_gate.touch()
                until(lambda: session.snapshot()["phase"] == "RUNNING")
                self.assertTrue(runtime.mapping_marker.exists())
                session.stop()
                session.wait_until_finished(8)
                done = session.snapshot()
                self.assertEqual((done["phase"], done["save_status"]), ("IDLE", "saved"), done["error"])
                self.assertEqual(binary_pcd_points(Path(done["map_path"])), 2)
                self.assertTrue(Path(done["manifest_path"]).is_file())
            finally:
                session.stop()
                session.wait_until_finished(8)

    def test_s7_refuses_existing_and_racing_external_master(self):
        class ForeignMasterRuntime(FakeLivoRuntime):
            def master_pid(self):
                return os.getpid() if super().master_pid() is not None else None

        with tempfile.TemporaryDirectory() as tmp:
            ws = Path(tmp)
            _populate_mock_workspace(ws)
            profile = yaml.safe_load((CONSOLE / "scenarios/s7_fastlivo2_lio.yaml").read_text())
            profile.update(startup_timeout=2, minimum_free_bytes=0)
            for existing in (True, False):
                with self.subTest(existing=existing):
                    runtime = ForeignMasterRuntime(ws)
                    runtime._master = existing
                    session = FastLivoSession(runtime, profile)
                    session.start(S7Settings())
                    try:
                        session.wait_until_finished(5)
                        state = session.snapshot()
                        self.assertEqual(state["phase"], "ERROR")
                        self.assertIn("ROS Master", state["error"])
                        self.assertIsNone(state["map_path"])
                        self.assertFalse(session.children)
                        self.assertFalse(any(log["line"].startswith("已启动 probe") for log in state["logs"]))
                    finally:
                        session.stop()
                        session.wait_until_finished(5)

    def test_s7_probe_resets_source_windows_and_rejects_foreign_tf(self):
        publishers = livo_publishers("s7_test_a")
        mapper = publishers["/fast_livo2/odometry"]
        tracker = LivoProbeTracker(publishers)
        graph = {topic: [node] for topic, node in publishers.items()}
        identities = {node: (100 + index, 200 + index) for index, node in enumerate(dict.fromkeys(publishers.values()))}
        odom = "/fast_livo2/odometry"
        tf = (mapper, "camera_init", "aft_mapped")
        self.assertFalse(tracker.accept_topic(odom, mapper, 500.0, 500.0, 10.0))
        tracker.update_master_graph(graph, identities)
        for index in range(4):
            stamp = 500.0 + 0.12 * index
            sampled_at = 10.0 + 0.12 * index
            self.assertTrue(tracker.accept_topic(odom, mapper, stamp, stamp, sampled_at))
            self.assertTrue(tracker.accept_tf(*tf, stamp, False, stamp, sampled_at))
        state = tracker.snapshot(10.4)
        self.assertTrue(state["topics"][odom]["ready"])
        self.assertTrue(state["tf"])
        self.assertEqual(state["tf_publisher"], mapper)
        tracker.update_master_graph({}, {})
        self.assertFalse(tracker.snapshot(10.4)["topics"][odom]["ready"])
        self.assertFalse(tracker.snapshot(10.4)["tf"])
        for wrong_caller, static in ((livo_publishers("s7_old")[odom], False), (mapper, True)):
            with self.subTest(wrong_caller=wrong_caller, static=static):
                foreign = LivoProbeTracker(publishers)
                foreign.update_master_graph(graph, identities)
                self.assertFalse(foreign.accept_tf(wrong_caller, "camera_init", "aft_mapped", 501.0,
                                                   static, 501.0, 11.0))
                self.assertIn("归属冲突", foreign.snapshot(11.0)["fault"])
        tracker.update_master_graph(dict(graph, **{odom: [mapper, livo_publishers("s7_old")[odom]]}), identities)
        self.assertIn("冲突发布者", tracker.snapshot(11.0)["fault"])

    def test_project_registry_five_slam_projects_zed_vid_and_blocked_extensions(self):
        with tempfile.TemporaryDirectory() as tmp:
            ws = Path(tmp)
            _populate_mock_workspace(ws)
            fake_devices = {
                "lidar_eno1": {"id": "lidar_eno1", "label": "Helios", "ok": True, "detail": "eno1 ok"},
                "imu_serial": {"id": "imu_serial", "label": "HI12H3", "ok": True, "detail": "ttyUSB0 ok"},
                "zed_usb": {"id": "zed_usb", "label": "ZED 2i", "ok": False, "detail": "ZED SDK 已装，未插入 USB 2b03 相机"},
                "scout_can0": {"id": "scout_can0", "label": "Scout CAN", "ok": False, "detail": "no can0"},
                "display": {"id": "display", "label": "DISPLAY", "ok": False, "detail": "headless"},
            }
            reg = ProjectRegistry(ws, CONSOLE / "scenarios/extensions", device_prober=lambda: fake_devices)
            data = reg.inspect()
            by_id = {p["id"]: p for p in data["projects"]}

            slam_ids = [p["id"] for p in data["projects"] if p["category"] == "slam"]
            self.assertEqual(slam_ids, ["s3", "s7", "s2", "s5", "s6"])
            self.assertTrue(by_id["s3"]["ready_now"])
            self.assertTrue(by_id["s7"]["ready_now"])
            self.assertTrue(by_id["s2"]["ready_now"])
            self.assertFalse(by_id["s5"]["ready_now"])
            self.assertFalse(by_id["s6"]["ready_now"])
            self.assertFalse(by_id["ext_fast_livo2_visual"]["supported"])
            self.assertGreaterEqual(len(by_id["ext_fast_livo2_visual"]["blocking_gates"]), 3)
            self.assertFalse(by_id["ext_ros2_slam"]["supported"])

            with self.assertRaisesRegex(RuntimeError, "外参"):
                reg.start_extension("ext_fast_livo2_visual")
            with self.assertRaisesRegex(RuntimeError, "ROS 2"):
                reg.start_extension("ext_ros2_slam")

    def test_s7_fast_livo2_configs_lifecycle_archive_and_reflux_rejection(self):
        with tempfile.TemporaryDirectory() as tmp:
            ws = Path(tmp)
            _populate_mock_workspace(ws)
            # Plant a pre-existing PCD and pose file to verify non-overwrite isolation before start
            old_pcd = ws / "src/FAST-LIVO2/Log/pcd/all_raw_points.pcd"
            write_binary_pcd(old_pcd, [(9.0, 9.0, 9.0)])
            (ws / "src/FAST-LIVO2/Log/pcd/lidar_poses.txt").write_text("old_pose\n", encoding="utf-8")
            (ws / "src/FAST-LIVO2/Log/result/old_seq.txt").write_text("old_evo\n", encoding="utf-8")

            profile = yaml.safe_load((CONSOLE / "scenarios/s7_fastlivo2_lio.yaml").read_text(encoding="utf-8"))
            profile["startup_timeout"] = 4
            profile["minimum_free_bytes"] = 0
            livo = FastLivoSession(FakeLivoRuntime(ws, "normal"), profile, mapping_stop_timeout=5)
            settings = S7Settings(
                voxel_size=0.3,
                filter_size_surf=0.2,
                save_pcd=True,
                save_pose=True,
                output=OutputSettings(output_dir="data/maps/fast_livo2", map_name="livo_unit"),
            )
            livo.start(settings)
            deadline = time.monotonic() + 4
            while livo.snapshot()["phase"] != "RUNNING" and time.monotonic() < deadline:
                time.sleep(0.03)
            snap = livo.snapshot()
            self.assertEqual(snap["phase"], "RUNNING", snap["error"])
            self.assertTrue(snap["tf"])
            self.assertTrue(snap["topics"]["/fast_livo2/odometry"]["ready"])

            # Check generated configs: native /rslidar_points, visual_enabled=false, camera_config preserved, NO adapter
            cfg_dir = Path(snap["log_directory"]) / "cfg"
            livo_yaml = yaml.safe_load((cfg_dir / "livo_params.yaml").read_text(encoding="utf-8"))
            self.assertEqual(livo_yaml["common"]["lid_topic"], "/rslidar_points")
            self.assertEqual(livo_yaml["common"]["img_en"], 0)
            self.assertEqual(livo_yaml["lio"]["voxel_size"], 0.3)
            launch_xml = (cfg_dir / "livo_mapping.launch").read_text(encoding="utf-8")
            self.assertIn('name="visual_enabled" default="false"', launch_xml)
            self.assertIn("camera_zed2i_rectified.yaml", launch_xml)
            self.assertNotIn("helios_to_fastlio", launch_xml)

            # Verify pre-existing files were isolated into *_before_start
            backups = list((ws / "data/maps/fast_livo2").glob("*_before_start/all_raw_points.pcd"))
            self.assertEqual(len(backups), 1)

            livo.stop()
            livo.wait_until_finished(5)
            self.assertIsNone(livo.worker)
            done = livo.snapshot()
            self.assertEqual(done["phase"], "IDLE", done["error"])
            self.assertEqual(done["save_status"], "saved")
            self.assertEqual(binary_pcd_points(Path(done["map_path"])), 2)
            manifest = json.loads(Path(done["manifest_path"]).read_text(encoding="utf-8"))
            self.assertEqual(manifest["mode"], "lio_only")
            self.assertEqual(manifest["pose_status"], "saved")
            kinds = {a["kind"] for a in manifest["artifacts"]}
            self.assertEqual(kinds, {"pcd", "lidar_poses", "evo_trajectory"})
            self.assertEqual(len(recent_livo_archives(ws)), 1)

            # Verify reflux copy of previous PCD is strictly rejected!
            write_binary_pcd(old_pcd, [(7.0, 7.0, 7.0)])
            livo_bad = FastLivoSession(FakeLivoRuntime(ws, "reflux"), profile, mapping_stop_timeout=5)
            livo_bad.start(S7Settings())
            deadline = time.monotonic() + 4
            while livo_bad.snapshot()["phase"] != "RUNNING" and time.monotonic() < deadline:
                time.sleep(0.03)
            livo_bad.stop()
            livo_bad.wait_until_finished(5)
            self.assertIsNone(livo_bad.worker)
            bad_snap = livo_bad.snapshot()
            self.assertEqual(bad_snap["phase"], "ERROR")
            self.assertEqual(bad_snap["save_status"], "failed")
            self.assertIsNone(bad_snap["manifest_path"])

    def test_cross_project_mutex_returns_409_while_s7_active(self):
        with tempfile.TemporaryDirectory() as tmp:
            ws = Path(tmp)
            _populate_mock_workspace(ws)
            profile = yaml.safe_load((CONSOLE / "scenarios/s7_fastlivo2_lio.yaml").read_text(encoding="utf-8"))
            profile["startup_timeout"] = 4
            profile["minimum_free_bytes"] = 0
            livo = FastLivoSession(FakeLivoRuntime(ws, "normal"), profile, mapping_stop_timeout=5)
            s3 = Session(OfflineRuntime(ws, "normal"), load_profile())
            app = create_app(session=s3, livo=livo, pin="mutex-pin")
            client = TestClient(app, base_url="http://testserver")
            headers = {"Origin": "http://testserver"}
            r = client.post("/api/v1/auth/login", json={"pin": "mutex-pin"}, headers=headers)
            cookies = {"s3_console_session": r.cookies["s3_console_session"]}

            start_s7 = client.post("/api/v1/livo/start", json={}, headers=headers, cookies=cookies)
            self.assertEqual(start_s7.status_code, 202)
            try:
                conflict_s3 = client.post("/api/v1/session/start", json=load_profile().settings.model_dump(),
                                          headers=headers, cookies=cookies)
                self.assertEqual(conflict_s3.status_code, 409)
                self.assertIn("S7", conflict_s3.json()["detail"])

                conflict_ext = client.post("/api/v1/extensions/ext_fast_livo2_visual/start",
                                           headers=headers, cookies=cookies)
                self.assertEqual(conflict_ext.status_code, 409)
            finally:
                client.post("/api/v1/livo/stop", headers=headers, cookies=cookies)
                livo.wait_until_finished(5)


class NavVisionBagAndTakeoverTests(unittest.TestCase):
    def test_s2_s4_map_scan_launch_generation_and_hard_locked_nav_motion(self):
        with tempfile.TemporaryDirectory() as tmp:
            ws = Path(tmp)
            _populate_mock_workspace(ws)
            map_dir = ws / "data/maps/cartographer/demo_run"
            map_dir.mkdir(parents=True)
            (map_dir / "map.pgm").write_bytes(b"P5\n4 4\n255\n" + bytes(16))
            (map_dir / "map.yaml").write_text(
                "image: map.pgm\nresolution: 0.05\norigin: [-1.0, -1.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n",
                encoding="utf-8",
            )
            maps = scan_2d_maps(ws)
            self.assertEqual(len(maps), 1)
            self.assertEqual(maps[0]["size"], [4, 4])

            # S4 non-zero motion unlock must be rejected by schema
            with self.assertRaisesRegex(ValueError, "禁用"):
                S4Settings(enable_nav_motion=True)

            cfg_dir = ws / "cfg"
            cfg_dir.mkdir()
            write_s2_configs(cfg_dir, S2Settings(use_scout=True, resolution=0.02, lidar_z=0.45), "/console_s2/cmd_vel")
            scout_xml = (cfg_dir / "scout.launch").read_text(encoding="utf-8")
            self.assertIn('name="simulated_robot" value="false"', scout_xml)
            self.assertIn('name="pub_tf" value="false"', scout_xml)

            s4 = S4Settings(
                map_file=maps[0]["rel_path"],
                initial_pose_x=1.2, initial_pose_y=-0.5, initial_pose_a=0.3,
                min_height=0.15, max_height=1.1, max_vel_x=0.25, max_vel_theta=0.5,
            )
            write_s4_configs(ws, cfg_dir, s4, "/console_s4/final_cmd", "/console_s4/nav_cmd", maps[0]["yaml_path"])
            nav_tree = ET.parse(cfg_dir / "s4_navigation.launch").getroot()
            mb = nav_tree.find("node[@name='move_base']")
            remaps = {r.get("from"): r.get("to") for r in mb.findall("remap")}
            self.assertEqual(remaps["cmd_vel"], "/console_s4/nav_cmd")

    def test_s5_s6_vision_configs_stray_isolation_and_archive(self):
        with tempfile.TemporaryDirectory() as tmp:
            ws = Path(tmp)
            _populate_mock_workspace(ws)
            stray = ws / "src/orb_slam3_ros/CameraTrajectory.txt"
            stray.write_text("stray_pose\n", encoding="utf-8")
            moved = preserve_orbslam_strays(ws, "s5_test_01")
            self.assertEqual(len(moved), 1)
            self.assertFalse(stray.exists())

            cfg_dir = ws / "cfg"
            traj_dir = ws / "traj"
            csv_dir = ws / "csv"
            for d in (cfg_dir, traj_dir, csv_dir):
                d.mkdir()
            launch = write_s5_launch(ws, cfg_dir, traj_dir, csv_dir, S5Settings())
            self.assertTrue(launch.is_file())

            (traj_dir / "CameraTrajectory.txt").write_text("1.0 0 0 0 0 0 0 1\n2.0 1 0 0 0 0 0 1\n", encoding="utf-8")
            target = _prepare_output_target(ws, OutputSettings(map_name="orb_run"), "data/trajectories/orbslam3", ("data",), 0)
            rec = publish_vision_archive(
                "s5", "s5_test_01", "orb_run", target,
                [(traj_dir / "CameraTrajectory.txt", "trajectory")],
                {"mode": "stereo_inertial"},
            )
            self.assertEqual(rec["status"], "saved")
            self.assertTrue(Path(rec["map_path"]).is_file())

            vrun = VisionRuntime(ws)
            cmd = vrun.s6_command(S6Settings(loop_closure=True, serial_number=30889677), ws / "vins_out")
            self.assertIn("--loop", cmd)
            self.assertIn("30889677", cmd)

    def test_bag_recorder_low_space_auto_seal(self):
        class FakeBagRuntime(BagRuntime):
            def __init__(self, workspace: Path):
                super().__init__(workspace)
                self.min_start_free_bytes = 1024
                self.calls = 0

            def master_online(self):
                return True

            def free_bytes(self, directory: Path) -> int:
                self.calls += 1
                # First 2 checks > 2 GiB, then drop below 1 GiB to trigger auto-SIGINT seal!
                return 3 * 1024 ** 3 if self.calls <= 2 else 512 * 1024 ** 2

            def spawn_bag(self, bag_path: Path, topics, log_file: Path):
                code = (
                    "import signal,sys,time\n"
                    "from pathlib import Path\n"
                    f"bag = Path({str(bag_path)!r})\n"
                    "bag.write_bytes(b'ROSBAG_ACTIVE')\n"
                    "def seal(*_):\n"
                    "    bag.write_bytes(b'#ROSBAG V2.0\\nSEALED')\n"
                    "    raise SystemExit(0)\n"
                    "signal.signal(signal.SIGINT, seal)\n"
                    "time.sleep(30)\n"
                )
                return subprocess.Popen([sys.executable, "-c", code], start_new_session=True)

            def inspect_bag(self, bag_path: Path):
                return {"duration": 1.2, "messages": 42, "size": bag_path.stat().st_size}

        with tempfile.TemporaryDirectory() as tmp:
            ws = Path(tmp)
            (ws / "data").mkdir()
            recorder = BagRecorder(FakeBagRuntime(ws), ("data",))
            recorder.start(BagStartRequest(scenario="s7", topics=["/rslidar_points", "/imu/data"], bag_name="auto_seal"))
            recorder.wait_until_finished(5)
            self.assertIsNone(recorder.worker)
            snap = recorder.snapshot()
            self.assertEqual(snap["phase"], "IDLE")
            self.assertTrue(snap["low_space_warning"])
            self.assertTrue(Path(snap["bag_path"]).read_bytes().endswith(b"SEALED"))
            self.assertTrue(Path(snap["manifest_path"]).is_file())

    def test_external_process_takeover_verifies_uid_and_starttime(self):
        fake_stat = "12345 (roslaunch) S 1 12345 12345 0 -1 4194304 " + " ".join(["0"] * 12) + " 987654 0 0\n"
        uid = os.getuid()
        fake_status = f"Name:\troslaunch\nUid:\t{uid}\t{uid}\t{uid}\t{uid}\n"
        with tempfile.TemporaryDirectory() as fake_proc_str:
            fake_proc = Path(fake_proc_str)
            p1 = fake_proc / "999990"
            p1.mkdir()
            (p1 / "cmdline").write_bytes(b"/opt/ros/noetic/bin/fastlivo_mapping\x00")
            (p1 / "stat").write_text(fake_stat, encoding="utf-8")
            (p1 / "status").write_text(fake_status, encoding="utf-8")

            p2 = fake_proc / "999991"
            p2.mkdir()
            (p2 / "cmdline").write_bytes(b"/usr/bin/roscore\x00")
            (p2 / "stat").write_text(fake_stat, encoding="utf-8")
            (p2 / "status").write_text("Name:\troscore\nUid:\t0\t0\t0\t0\n", encoding="utf-8")

            found = list_external_conflicts(proc_root=fake_proc)
            by_pid = {item["pid"]: item for item in found}
            self.assertEqual(by_pid[999990]["role"], "fast_livo2")
            self.assertTrue(by_pid[999990]["takeable"])
            self.assertFalse(by_pid[999991]["takeable"])

            # Mismatched start_time must raise RuntimeError
            with self.assertRaisesRegex(RuntimeError, "身份已变化"):
                takeover_external_conflicts(
                    TakeoverRequest(confirm=True, targets=[TakeoverTarget(pid=999990, start_time=987655)]),
                    proc_root=fake_proc,
                )

            signals_sent = []
            def fake_kill(pid, sig):
                signals_sent.append((pid, sig))
                shutil.rmtree(fake_proc / str(pid), ignore_errors=True)

            res = takeover_external_conflicts(
                TakeoverRequest(confirm=True, targets=[TakeoverTarget(pid=999990, start_time=987654)]),
                proc_root=fake_proc,
                kill_fn=fake_kill,
            )
            self.assertEqual(res["stopped_pids"], [999990])
            self.assertEqual(signals_sent, [(999990, signal.SIGINT)])


if __name__ == "__main__":
    unittest.main()
