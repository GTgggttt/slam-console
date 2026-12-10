"""Isolated tests for vehicle-side chassis movement teleop and double opt-in safety gates."""
import ipaddress
import json
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from fastapi.testclient import TestClient
from pydantic import ValidationError

from app.config import CONSOLE, load_profile
from app.hardware import HardwareRuntime, HardwareSession, HardwareSettings, TeleopRequest
from app.lan_security import LanSecurityPolicy
from app.main import _load_yaml_profiles, create_app
from app.nav_slam import NavSlamRuntime, NavSlamSession, S2Settings, S4Settings
from app.session import Session
from tests.test_s3 import OfflineRuntime


WORKER_HARNESS = """
import json
import os
import sys
from types import SimpleNamespace as NS
from unittest.mock import patch
from app import drive_worker

def publish(message):
    with open(sys.argv[2], "a", encoding="utf-8") as stream:
        stream.write(json.dumps([round(float(message.linear.x), 4), round(float(message.angular.z), 4)]) + "\\n")

class Master:
    def __init__(self, *args, **kwargs): pass
    def __enter__(self): return self
    def __exit__(self, *args): pass
    def getSystemState(self, caller):
        return 1, "", [[["/unit/final", [caller]]], [["/scout_base_node", []]], []]

rospy = NS(
    init_node=lambda *args, **kwargs: None,
    Publisher=lambda *args, **kwargs: NS(publish=publish, get_num_connections=lambda: 1),
    get_name=lambda: "/console_drive",
    is_shutdown=lambda: False,
)
twist = lambda: NS(linear=NS(x=0.0), angular=NS(z=0.0))
feedback = NS(sample=lambda now: "v2", close=lambda: None, runtime_validated=True)
os.environ["ROS_MASTER_URI"] = "http://127.0.0.1:1"
with patch.dict(sys.modules, {"rospy": rospy, "geometry_msgs.msg": NS(Twist=twist)}):
    with patch("xmlrpc.client.ServerProxy", Master), patch.object(drive_worker, "CanFeedback", return_value=feedback):
        drive_worker.main(
            sys.argv[1],
            "/unit/final",
            "/scout_base_node",
            sys.argv[3],
            "",
            "0",
            sys.argv[4],
            sys.argv[5],
            sys.argv[6],
        )
"""


def _wait_ready_summary(worker, guard_path: Path, timeout: float = 4.0) -> dict:
    deadline = time.monotonic() + timeout
    last = {}
    while time.monotonic() < deadline and worker.poll() is None:
        line = worker.stdout.readline()
        if line and line.startswith("{"):
            try:
                last = json.loads(line)
            except ValueError:
                continue
            if guard_path.exists() and last.get("ready"):
                return last
    raise AssertionError(f"drive_worker did not become ready (poll={worker.poll()}, last={last})")


def _ipc_call(guard_path: Path, payload: dict) -> dict:
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as client:
        client.bind("\0teleop-test-" + os.urandom(8).hex())
        client.connect(str(guard_path))
        client.settimeout(0.8)
        client.send(json.dumps(payload).encode("utf-8"))
        return json.loads(client.recv(2048))


class ChassisTeleopTests(unittest.TestCase):
    def test_drive_worker_requires_double_lock_before_allowing_manual_motion(self):
        with tempfile.TemporaryDirectory(prefix="teleop-locked-") as tmp:
            guard = Path(tmp) / "guard"
            output = Path(tmp) / "output"
            env = dict(os.environ)
            env["CONSOLE_SCOUT_STATIC_WINDOW"] = "1"
            env.pop("CONSOLE_SCOUT_MOTION_WINDOW", None)
            with subprocess.Popen(
                [sys.executable, "-c", WORKER_HARNESS, str(guard), str(output),
                 str(os.getpid()), "0.35", "0.80", "1"],
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            ) as worker:
                try:
                    summary = _wait_ready_summary(worker, guard)
                    self.assertFalse(summary["motion_allowed"])
                    self.assertFalse(summary["nav_allowed"])
                    reply = _ipc_call(guard, {"action": "acquire"})
                    self.assertIn("error", reply)
                finally:
                    worker.kill()
                    worker.wait(timeout=3)
            samples = [json.loads(line) for line in output.read_text(encoding="utf-8").splitlines() if line]
            self.assertGreaterEqual(len(samples), 2)
            self.assertTrue(all(sample == [0.0, 0.0] for sample in samples))

    def test_drive_worker_manual_motion_clamps_watchdog_release_and_estop(self):
        with tempfile.TemporaryDirectory(prefix="teleop-armed-") as tmp:
            guard = Path(tmp) / "guard"
            output = Path(tmp) / "output"
            env = dict(os.environ)
            env["CONSOLE_SCOUT_STATIC_WINDOW"] = "1"
            env["CONSOLE_SCOUT_MOTION_WINDOW"] = "1"
            # Intentionally request excessive speed limits to verify HARD_MAX clamps (0.50 / 1.00)
            with subprocess.Popen(
                [sys.executable, "-c", WORKER_HARNESS, str(guard), str(output),
                 str(os.getpid()), "0.95", "2.40", "1"],
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            ) as worker:
                try:
                    summary = _wait_ready_summary(worker, guard)
                    self.assertTrue(summary["motion_allowed"])
                    self.assertFalse(summary["nav_allowed"])
                    self.assertEqual(summary["max_linear"], 0.5)
                    self.assertEqual(summary["max_angular"], 1.0)

                    # 1. Acquire lease & verify single-owner exclusion
                    acq = _ipc_call(guard, {"action": "acquire"})
                    self.assertIn("lease", acq)
                    self.assertIn("challenge", acq)
                    dup = _ipc_call(guard, {"action": "acquire"})
                    self.assertIn("error", dup)

                    # 2. Send normal forward + turn vector and confirm rotating challenge
                    old_ch = acq["challenge"]
                    drv1 = _ipc_call(guard, {
                        "action": "drive",
                        "lease": acq["lease"],
                        "challenge": old_ch,
                        "deadman": True,
                        "linear": 0.22,
                        "angular": -0.35,
                    })
                    self.assertIn("challenge", drv1)
                    self.assertNotEqual(drv1["challenge"], old_ch)

                    # Replaying old challenge must fail
                    replay = _ipc_call(guard, {
                        "action": "drive",
                        "lease": acq["lease"],
                        "challenge": old_ch,
                        "deadman": True,
                        "linear": 0.22,
                        "angular": -0.35,
                    })
                    self.assertIn("error", replay)

                    # 3. Excessive velocity must be hard-clamped to (0.5, -1.0)
                    drv2 = _ipc_call(guard, {
                        "action": "drive",
                        "lease": acq["lease"],
                        "challenge": drv1["challenge"],
                        "deadman": True,
                        "linear": 0.90,
                        "angular": -2.00,
                    })
                    self.assertIn("challenge", drv2)
                    time.sleep(0.04)

                    # 4. Release immediately returns output to zero
                    rel = _ipc_call(guard, {"action": "release", "lease": acq["lease"]})
                    self.assertNotIn("error", rel)
                    time.sleep(0.04)
                    tail_after_release = [
                        json.loads(line) for line in output.read_text(encoding="utf-8").splitlines()[-2:]
                    ]
                    self.assertEqual(tail_after_release[-1], [0.0, 0.0])

                    # 5. Deadman watchdog auto-zero after >250 ms without renewal
                    acq2 = _ipc_call(guard, {"action": "acquire"})
                    drv3 = _ipc_call(guard, {
                        "action": "drive",
                        "lease": acq2["lease"],
                        "challenge": acq2["challenge"],
                        "deadman": True,
                        "linear": -0.18,
                        "angular": 0.40,
                    })
                    self.assertIn("challenge", drv3)
                    time.sleep(0.36)
                    tail_after_timeout = [
                        json.loads(line) for line in output.read_text(encoding="utf-8").splitlines()[-3:]
                    ]
                    self.assertTrue(all(sample == [0.0, 0.0] for sample in tail_after_timeout))

                    # 6. E-Stop zeroes output and blocks acquire until reset
                    acq3 = _ipc_call(guard, {"action": "acquire"})
                    _ipc_call(guard, {
                        "action": "drive",
                        "lease": acq3["lease"],
                        "challenge": acq3["challenge"],
                        "deadman": True,
                        "linear": 0.25,
                        "angular": 0.0,
                    })
                    estop = _ipc_call(guard, {"action": "estop"})
                    self.assertTrue(estop["estopped"])
                    self.assertIn("error", _ipc_call(guard, {"action": "acquire"}))
                    time.sleep(0.04)
                    tail_after_estop = [
                        json.loads(line) for line in output.read_text(encoding="utf-8").splitlines()[-2:]
                    ]
                    self.assertEqual(tail_after_estop[-1], [0.0, 0.0])
                finally:
                    worker.kill()
                    worker.wait(timeout=3)

            samples = [json.loads(line) for line in output.read_text(encoding="utf-8").splitlines() if line]
            self.assertIn([0.22, -0.35], samples)
            self.assertIn([0.5, -1.0], samples)
            self.assertIn([-0.18, 0.4], samples)
            self.assertIn([0.25, 0.0], samples)

    def test_settings_validation_and_session_motion_gates(self):
        # TeleopRequest rejects NaN, out-of-range speeds, and extra fields
        with self.assertRaises(ValidationError):
            TeleopRequest(action="drive", run_id="r1", linear=float("nan"))
        with self.assertRaises(ValidationError):
            TeleopRequest(action="drive", run_id="r1", linear=0.8)
        with self.assertRaises(ValidationError):
            TeleopRequest(action="drive", run_id="r1", angular=-1.5)
        with self.assertRaises(ValidationError):
            TeleopRequest(action="acquire", run_id="r1", rogue="x")

        # S4 autonomous nav motion remains hard-rejected while manual teleop toggle is valid
        with self.assertRaises(ValidationError):
            S4Settings(map_file="data/maps/cartographer/demo/map.yaml", enable_nav_motion=True)
        self.assertTrue(S4Settings(map_file="data/maps/cartographer/demo/map.yaml", enable_motion=True).enable_motion)

        with tempfile.TemporaryDirectory() as tmp:
            ws = Path(tmp)
            with patch.dict(os.environ, {"CONSOLE_SCOUT_STATIC_WINDOW": "1"}, clear=False):
                os.environ.pop("CONSOLE_SCOUT_MOTION_WINDOW", None)
                hw = HardwareSession(HardwareRuntime(ws), _load_yaml_profiles("s[01]_*.yaml"))
                self.assertTrue(hw.runtime.drive_window)
                self.assertFalse(hw.runtime.motion_window)
                with self.assertRaisesRegex(RuntimeError, "CONSOLE_SCOUT_MOTION_WINDOW=1"):
                    hw.start(HardwareSettings(
                        scenario="s0", modules=["scout"], confirm_drive=True, enable_motion=True
                    ))

                nav = NavSlamSession(NavSlamRuntime(ws), _load_yaml_profiles("s[24]_*.yaml"))
                with self.assertRaisesRegex(RuntimeError, "CONSOLE_SCOUT_MOTION_WINDOW=1"):
                    nav.start_s2(S2Settings(use_scout=True, confirm_drive=True, enable_motion=True))
                with self.assertRaisesRegex(RuntimeError, "CONSOLE_SCOUT_MOTION_WINDOW=1"):
                    nav.start_s4(S4Settings(
                        map_file="data/maps/cartographer/demo/map.yaml",
                        confirm_drive=True, enable_motion=True,
                    ))

    def test_api_teleop_works_on_local_and_lan_https_while_preserving_local_only_gates(self):
        with tempfile.TemporaryDirectory(prefix="teleop-api-") as tmp:
            ws = Path(tmp)
            guard = ws / "guard"
            output = ws / "output"
            env = dict(os.environ, CONSOLE_SCOUT_STATIC_WINDOW="1", CONSOLE_SCOUT_MOTION_WINDOW="1")

            with subprocess.Popen(
                [sys.executable, "-c", WORKER_HARNESS, str(guard), str(output),
                 str(os.getpid()), "0.35", "0.80", "1"],
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            ) as worker:
                try:
                    summary = _wait_ready_summary(worker, guard)
                    with patch.dict(os.environ, env, clear=False):
                        policy = LanSecurityPolicy(
                            mode="lan",
                            allowed_hosts=["127.0.0.1", "192.168.1.114"],
                            trusted_cidrs=["127.0.0.0/8", "192.168.1.0/24"],
                            trusted_proxies=["127.0.0.1"],
                            require_https_lan=True,
                            allow_testclient=True,
                        )
                        hw = HardwareSession(HardwareRuntime(ws), _load_yaml_profiles("s[01]_*.yaml"))
                        # Wire active running Scout session to the live offline drive_worker IPC socket
                        hw.worker = threading.Thread(target=lambda: None)
                        hw.phase = "RUNNING"
                        hw.run_id = "s0-teleop-live"
                        hw.settings = HardwareSettings(
                            scenario="s0", modules=["scout"], confirm_drive=True, enable_motion=True
                        )
                        hw.ipc_dir = ws
                        hw.safety = summary
                        hw.safety_at = time.monotonic()
                        hw.can_protocol = "v2"

                        s3 = Session(OfflineRuntime(ws, "normal"), load_profile())
                        nav = NavSlamSession(NavSlamRuntime(ws), _load_yaml_profiles("s[24]_*.yaml"))
                        app = create_app(
                            session=s3, hardware=hw, nav_slam=nav,
                            pin="teleop-pin-7777", lan_policy=policy,
                        )
                        client = TestClient(app, base_url="http://127.0.0.1:8088")

                        # 1. Local loopback teleop via unified /api/v1/chassis/teleop
                        local_login = client.post("/api/v1/auth/login", json={"pin": "teleop-pin-7777"})
                        self.assertEqual(local_login.status_code, 200)
                        local_cookies = {"s3_console_session": local_login.cookies["s3_console_session"]}

                        ov = client.get("/api/v1/overview", cookies=local_cookies).json()
                        self.assertTrue(ov["motion_window"])
                        self.assertTrue(ov["motion_window_armed"])
                        self.assertTrue(ov["active"]["has_chassis"])
                        self.assertTrue(ov["active"]["motion_allowed"])

                        acq = client.post(
                            "/api/v1/chassis/teleop",
                            json={"action": "acquire", "run_id": "s0-teleop-live"},
                            cookies=local_cookies,
                        )
                        self.assertEqual(acq.status_code, 200, acq.text)
                        lease = acq.json()["lease"]
                        challenge = acq.json()["challenge"]

                        drv = client.post(
                            "/api/v1/chassis/teleop",
                            json={
                                "action": "drive", "run_id": "s0-teleop-live",
                                "lease": lease, "challenge": challenge,
                                "deadman": True, "linear": 0.20, "angular": 0.30,
                            },
                            cookies=local_cookies,
                        )
                        self.assertEqual(drv.status_code, 200, drv.text)

                        rel = client.post(
                            "/api/v1/chassis/teleop",
                            json={"action": "release", "run_id": "s0-teleop-live", "lease": lease},
                            cookies=local_cookies,
                        )
                        self.assertEqual(rel.status_code, 200, rel.text)

                        # Legacy /api/v1/hardware/control contract keeps rejecting action="drive" with 422
                        legacy = client.post(
                            "/api/v1/hardware/control",
                            json={"action": "drive", "run_id": "s0-teleop-live"},
                            cookies=local_cookies,
                        )
                        self.assertEqual(legacy.status_code, 422)

                        # 2. Authenticated same-LAN HTTPS phone CAN teleop & E-Stop, CANNOT start Scout or reset
                        lan_headers = {
                            "Host": "192.168.1.114:8443",
                            "Origin": "https://192.168.1.114:8443",
                            "X-Forwarded-For": "192.168.1.50",
                            "X-Forwarded-Proto": "https",
                        }
                        with patch.object(
                            policy,
                            "_resolve_peer_and_scheme",
                            return_value=(ipaddress.ip_address("192.168.1.50"), False, "https"),
                        ):
                            lan_login = client.post(
                                "/api/v1/auth/login",
                                json={"pin": "teleop-pin-7777"},
                                headers=lan_headers,
                            )
                            self.assertEqual(lan_login.status_code, 200)
                            lan_cookies = {"s3_console_session": lan_login.cookies["s3_console_session"]}

                            lan_ov = client.get(
                                "/api/v1/overview",
                                headers={"Host": "192.168.1.114:8443"},
                                cookies=lan_cookies,
                            ).json()
                            self.assertFalse(lan_ov["local_operator"])
                            self.assertFalse(lan_ov["motion_window"])
                            self.assertTrue(lan_ov["motion_window_armed"])
                            self.assertTrue(lan_ov["active"]["motion_allowed"])

                            lan_acq = client.post(
                                "/api/v1/hardware/teleop",
                                json={"action": "acquire", "run_id": "s0-teleop-live"},
                                headers=lan_headers,
                                cookies=lan_cookies,
                            )
                            self.assertEqual(lan_acq.status_code, 200, lan_acq.text)
                            lan_drv = client.post(
                                "/api/v1/hardware/teleop",
                                json={
                                    "action": "drive",
                                    "run_id": "s0-teleop-live",
                                    "lease": lan_acq.json()["lease"],
                                    "challenge": lan_acq.json()["challenge"],
                                    "deadman": True,
                                    "linear": -0.15,
                                    "angular": -0.25,
                                },
                                headers=lan_headers,
                                cookies=lan_cookies,
                            )
                            self.assertEqual(lan_drv.status_code, 200, lan_drv.text)
                            lan_rel = client.post(
                                "/api/v1/hardware/teleop",
                                json={
                                    "action": "release",
                                    "run_id": "s0-teleop-live",
                                    "lease": lan_acq.json()["lease"],
                                },
                                headers=lan_headers,
                                cookies=lan_cookies,
                            )
                            self.assertEqual(lan_rel.status_code, 200, lan_rel.text)

                            # LAN phone still blocked (403) on real Scout start & E-Stop reset
                            self.assertEqual(
                                client.post(
                                    "/api/v1/hardware/start",
                                    json={"scenario": "s0", "modules": ["scout"], "confirm_drive": True},
                                    headers=lan_headers,
                                    cookies=lan_cookies,
                                ).status_code,
                                403,
                            )
                            self.assertEqual(
                                client.post(
                                    "/api/v1/hardware/control",
                                    json={"action": "reset", "run_id": "s0-teleop-live"},
                                    headers=lan_headers,
                                    cookies=lan_cookies,
                                ).status_code,
                                403,
                            )

                            # Disarmed static session (motion_allowed=False) refuses teleop with 409
                            hw.safety = dict(summary, motion_allowed=False)
                            hw.safety_at = time.monotonic()
                            blocked = client.post(
                                "/api/v1/chassis/teleop",
                                json={"action": "acquire", "run_id": "s0-teleop-live"},
                                headers=lan_headers,
                                cookies=lan_cookies,
                            )
                            self.assertEqual(blocked.status_code, 409)

                            # Switch active session to S2/S4 NavSlam and verify /api/v1/nav_slam/teleop + /api/v1/chassis/teleop
                            hw.worker = None
                            hw.phase = "IDLE"
                            nav.worker = threading.Thread(target=lambda: None)
                            nav.active_scenario = "s2"
                            nav.phase = "RUNNING"
                            nav.run_id = "s2-teleop-live"
                            nav.s2_settings = S2Settings(use_scout=True, confirm_drive=True, enable_motion=True)
                            nav.ipc_dir = ws
                            nav.safety = summary
                            nav.safety_at = time.monotonic()

                            nav_acq = client.post(
                                "/api/v1/nav_slam/teleop",
                                json={"action": "acquire", "run_id": "s2-teleop-live"},
                                headers=lan_headers,
                                cookies=lan_cookies,
                            )
                            self.assertEqual(nav_acq.status_code, 200, nav_acq.text)
                            nav_drv = client.post(
                                "/api/v1/chassis/teleop",
                                json={
                                    "action": "drive",
                                    "run_id": "s2-teleop-live",
                                    "lease": nav_acq.json()["lease"],
                                    "challenge": nav_acq.json()["challenge"],
                                    "deadman": True,
                                    "linear": 0.12,
                                    "angular": 0.0,
                                },
                                headers=lan_headers,
                                cookies=lan_cookies,
                            )
                            self.assertEqual(nav_drv.status_code, 200, nav_drv.text)
                            nav_rel = client.post(
                                "/api/v1/nav_slam/teleop",
                                json={
                                    "action": "release",
                                    "run_id": "s2-teleop-live",
                                    "lease": nav_acq.json()["lease"],
                                },
                                headers=lan_headers,
                                cookies=lan_cookies,
                            )
                            self.assertEqual(nav_rel.status_code, 200, nav_rel.text)
                finally:
                    worker.kill()
                    worker.wait(timeout=3)

            samples = [json.loads(line) for line in output.read_text(encoding="utf-8").splitlines() if line]
            self.assertIn([0.2, 0.3], samples)
            self.assertIn([-0.15, -0.25], samples)
            self.assertIn([0.12, 0.0], samples)

    def test_start_console_allow_chassis_motion_flag(self):
        script = CONSOLE / "start_console.sh"
        with tempfile.TemporaryDirectory(prefix="console-flag-") as tmp:
            fake_bin = Path(tmp) / "bin"
            fake_bin.mkdir()
            capture = Path(tmp) / "env.json"
            fake_py = fake_bin / "python3"
            fake_py.write_text(
                f"#!{sys.executable}\n"
                "import json, os\n"
                "with open(os.environ['CAPTURE_PATH'], 'w', encoding='utf-8') as f:\n"
                "    json.dump({\n"
                "        'static': os.environ.get('CONSOLE_SCOUT_STATIC_WINDOW'),\n"
                "        'motion': os.environ.get('CONSOLE_SCOUT_MOTION_WINDOW'),\n"
                "    }, f)\n",
                encoding="utf-8",
            )
            fake_py.chmod(0o755)
            base_env = dict(os.environ)
            base_env.pop("CONSOLE_SCOUT_STATIC_WINDOW", None)
            base_env.pop("CONSOLE_SCOUT_MOTION_WINDOW", None)
            base_env["PATH"] = f"{fake_bin}:{base_env.get('PATH', '')}"
            base_env["CONSOLE_PIN"] = "test-pin-1234"
            base_env["ROS_DISTRO"] = "noetic"
            base_env["CAPTURE_PATH"] = str(capture)

            # Default invocation must NOT arm motion or static window
            res_default = subprocess.run(
                ["bash", str(script)],
                cwd=CONSOLE,
                env=base_env,
                capture_output=True,
                text=True,
                timeout=10,
            )
            self.assertEqual(res_default.returncode, 0, res_default.stderr)
            seen_default = json.loads(capture.read_text(encoding="utf-8"))
            self.assertIsNone(seen_default["static"])
            self.assertIsNone(seen_default["motion"])

            # --allow-chassis-motion must export both CONSOLE_SCOUT_STATIC_WINDOW=1 and CONSOLE_SCOUT_MOTION_WINDOW=1
            res_armed = subprocess.run(
                ["bash", str(script), "--allow-chassis-motion"],
                cwd=CONSOLE,
                env=base_env,
                capture_output=True,
                text=True,
                timeout=10,
            )
            self.assertEqual(res_armed.returncode, 0, res_armed.stderr)
            seen_armed = json.loads(capture.read_text(encoding="utf-8"))
            self.assertEqual(seen_armed["static"], "1")
            self.assertEqual(seen_armed["motion"], "1")

            # --allow-remote-chassis-motion exports static + motion + remote_motion without requiring client IP
            fake_py.write_text(
                f"#!{sys.executable}\n"
                "import json, os\n"
                "with open(os.environ['CAPTURE_PATH'], 'w', encoding='utf-8') as f:\n"
                "    json.dump({\n"
                "        'static': os.environ.get('CONSOLE_SCOUT_STATIC_WINDOW'),\n"
                "        'motion': os.environ.get('CONSOLE_SCOUT_MOTION_WINDOW'),\n"
                "        'remote_motion': os.environ.get('CONSOLE_SCOUT_REMOTE_MOTION'),\n"
                "    }, f)\n",
                encoding="utf-8",
            )
            fake_py.chmod(0o755)
            res_remote = subprocess.run(
                ["bash", str(script), "--allow-remote-chassis-motion"],
                cwd=CONSOLE,
                env=base_env,
                capture_output=True,
                text=True,
                timeout=10,
            )
            self.assertEqual(res_remote.returncode, 0, res_remote.stderr)
            seen_remote = json.loads(capture.read_text(encoding="utf-8"))
            self.assertEqual(seen_remote["static"], "1")
            self.assertEqual(seen_remote["motion"], "1")
            self.assertEqual(seen_remote["remote_motion"], "1")

    def test_server_entry_dual_loopback_hosts_and_wildcard_rejection(self):
        from app.server_entry import _bind_tcp, build_listen_hosts

        self.assertEqual(build_listen_hosts("127.0.0.1", dual_loopback=True), ["127.0.0.1"])
        self.assertEqual(build_listen_hosts("192.168.1.170", dual_loopback=True), ["192.168.1.170", "127.0.0.1"])
        self.assertEqual(build_listen_hosts("192.168.1.170", dual_loopback=False), ["192.168.1.170"])
        for bad in ("0.0.0.0", "::", ""):
            with self.assertRaises(ValueError):
                build_listen_hosts(bad)

        sock = _bind_tcp("127.0.0.1", 0)
        try:
            self.assertGreater(sock.getsockname()[1], 0)
        finally:
            sock.close()

    def test_remote_chassis_motion_opt_in_unlocks_lan_s0_s1_s2_s4_while_keeping_reset_and_takeover_local(self):
        with tempfile.TemporaryDirectory(prefix="remote-motion-") as tmp:
            ws = Path(tmp)
            env = {
                "CONSOLE_SCOUT_STATIC_WINDOW": "1",
                "CONSOLE_SCOUT_MOTION_WINDOW": "1",
                "CONSOLE_SCOUT_REMOTE_MOTION": "1",
            }
            with patch.dict(os.environ, env, clear=False):
                os.environ.pop("CONSOLE_SCOUT_REMOTE_CLIENTS", None)
                policy = LanSecurityPolicy(
                    mode="lan",
                    allowed_hosts=["127.0.0.1", "192.168.1.170"],
                    trusted_cidrs=["127.0.0.0/8", "192.168.1.0/24"],
                    require_https_lan=True,
                    allow_testclient=False,
                )
                hw = HardwareSession(HardwareRuntime(ws), _load_yaml_profiles("s[01]_*.yaml"))
                nav = NavSlamSession(NavSlamRuntime(ws), _load_yaml_profiles("s[24]_*.yaml"))
                s3 = Session(OfflineRuntime(ws, "normal"), load_profile())
                app = create_app(
                    session=s3, hardware=hw, nav_slam=nav,
                    pin="remote-motion-pin", lan_policy=policy,
                )
                client = TestClient(app, base_url="https://192.168.1.170:8443")
                lan_headers = {
                    "Host": "192.168.1.170:8443",
                    "Origin": "https://192.168.1.170:8443",
                }
                with patch.object(
                    policy,
                    "_resolve_peer_and_scheme",
                    return_value=(ipaddress.ip_address("192.168.1.66"), False, "https"),
                ):
                    login = client.post("/api/v1/auth/login", json={"pin": "remote-motion-pin"}, headers=lan_headers)
                    self.assertEqual(login.status_code, 200, login.text)
                    cookies = {"s3_console_session": login.cookies["s3_console_session"]}

                    for path in ("overview", "hardware/scenarios", "nav_slam/scenarios"):
                        info = client.get("/api/v1/" + path, headers={"Host": "192.168.1.170:8443"}, cookies=cookies).json()
                        self.assertFalse(info["local_operator"])
                        self.assertTrue(info["remote_chassis_motion_allowed"], path)

                    with patch.object(hw, "start", return_value={"started": True}) as hw_start, \
                            patch.object(nav, "start_s2", return_value={"started": True}) as s2_start, \
                            patch.object(nav, "start_s4", return_value={"started": True}) as s4_start:
                        r_s0 = client.post(
                            "/api/v1/hardware/start",
                            json={"scenario": "s0", "modules": ["scout"], "confirm_drive": True, "enable_motion": True},
                            headers=lan_headers, cookies=cookies,
                        )
                        self.assertEqual(r_s0.status_code, 202, r_s0.text)
                        self.assertTrue(hw_start.call_args.args[0].enable_motion)

                        r_s1 = client.post(
                            "/api/v1/hardware/start",
                            json={"scenario": "s1", "confirm_drive": True, "enable_motion": True},
                            headers=lan_headers, cookies=cookies,
                        )
                        self.assertEqual(r_s1.status_code, 202, r_s1.text)
                        self.assertTrue(hw_start.call_args.args[0].enable_motion)

                        r_s2 = client.post(
                            "/api/v1/nav_slam/s2/start",
                            json={"use_scout": True, "confirm_drive": True, "enable_motion": True},
                            headers=lan_headers, cookies=cookies,
                        )
                        self.assertEqual(r_s2.status_code, 202, r_s2.text)
                        self.assertTrue(s2_start.call_args.args[0].enable_motion)

                        r_s4 = client.post(
                            "/api/v1/nav_slam/s4/start",
                            json={
                                "map_file": "data/maps/cartographer/demo/map.yaml",
                                "confirm_drive": True,
                                "enable_motion": True,
                            },
                            headers=lan_headers, cookies=cookies,
                        )
                        self.assertEqual(r_s4.status_code, 202, r_s4.text)
                        self.assertTrue(s4_start.call_args.args[0].enable_motion)

                    # Reset & process takeover MUST remain local-only (403 on LAN)
                    self.assertEqual(
                        client.post(
                            "/api/v1/hardware/control",
                            json={"action": "reset", "run_id": "x"},
                            headers=lan_headers, cookies=cookies,
                        ).status_code,
                        403,
                    )
                    self.assertEqual(
                        client.post(
                            "/api/v1/conflicts/takeover",
                            json={"confirm": True, "targets": [{"pid": 99999, "start_time": 12345}]},
                            headers=lan_headers, cookies=cookies,
                        ).status_code,
                        403,
                    )

    def test_nav_slam_safety_debounce_absorbs_transient_can_blip(self):
        from app.hardware import SAFETY_DEBOUNCE
        with tempfile.TemporaryDirectory(prefix="nav-debounce-") as tmp:
            ws = Path(tmp)
            nav = NavSlamSession(NavSlamRuntime(ws), _load_yaml_profiles("s[24]_*.yaml"))
            # Single transient CAN 0x211 blip (< SAFETY_DEBOUNCE) must not trip; recovery clears timer.
            self.assertFalse(nav._sustained("ready", False))
            self.assertFalse(nav._sustained("ready", True))
            self.assertNotIn("ready", nav.unhealthy_since)
            self.assertFalse(nav._sustained("ready", False))
            nav.unhealthy_since["ready"] -= SAFETY_DEBOUNCE
            self.assertTrue(nav._sustained("ready", False))
            # Driver connection timer stays independent of ready timer.
            self.assertFalse(nav._sustained("connected", False))
            nav.unhealthy_since["connected"] -= SAFETY_DEBOUNCE
            self.assertTrue(nav._sustained("connected", False))
            self.assertFalse(nav._sustained("ready", True))
            self.assertTrue(nav._sustained("connected", False))


if __name__ == "__main__":
    unittest.main()
