"""Explicit, per-client LAN permission for zero-speed S0 Scout startup only."""
import json
import os
import subprocess
import sys
import tempfile
import time
import unittest
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import patch

from fastapi.testclient import TestClient

from app.config import load_profile
from app.hardware import HardwareSession
from app.lan_security import LanSecurityPolicy
from app.main import create_app
from app.session import Session
from tests.test_chassis_teleop import WORKER_HARNESS
from tests.test_hardware import FakeRuntime
from tests.test_s3 import OfflineRuntime
from tests import test_startup_profile as startup_fixture


START = {"scenario": "s0", "modules": ["scout"], "confirm_drive": True}
ORIGIN = "https://192.0.2.2:8443"


class PeerApp:
    """Set an actual ASGI peer, so the real proxy/IP/origin logic is exercised."""
    def __init__(self, app):
        self.app, self.peer = app, "192.0.2.20"

    async def __call__(self, scope, receive, send):
        scope = dict(scope, client=(self.peer, 43210))
        await self.app(scope, receive, send)


class StaticRuntime(FakeRuntime):
    def spawn(self, command, settings, log_directory):
        if len(command) > 1 and Path(command[1]).stem == "drive_worker":
            self.manual_gate = command[10]
            self.calls.append("drive_worker")
            child = subprocess.Popen(
                [sys.executable, "-c", WORKER_HARNESS, command[2],
                 str(self.workspace / "output.jsonl"), command[5], command[8], command[9], command[10]],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True,
            )
            self.children.append(child)
            return child
        return super().spawn(command, settings, log_directory)


@contextmanager
def fixture(*, enabled="1", clients="192.0.2.20", static="1", mode="lan",
            failure=None, scheme="https", login=True, trusted_proxies=()):
    with tempfile.TemporaryDirectory(prefix="remote-s0-") as directory, patch.dict(os.environ, {
        "CONSOLE_SCOUT_REMOTE_CONTROL": enabled, "CONSOLE_SCOUT_REMOTE_CLIENTS": clients,
        "CONSOLE_SCOUT_STATIC_WINDOW": static, "CONSOLE_SCOUT_MOTION_WINDOW": "1",
        "ROS_MASTER_URI": "http://127.0.0.1:1",
    }):
        ws = Path(directory)
        runtime = StaticRuntime(ws, failure)
        runtime.drive_window = static == "1"
        hw = HardwareSession(runtime, {key: {"startup_timeout": 3} for key in ("s0", "s1")})
        policy = LanSecurityPolicy(
            mode=mode, allowed_hosts=["192.0.2.2"], trusted_cidrs=["192.0.2.0/24", "127.0.0.0/8"],
            trusted_proxies=trusted_proxies, require_https_lan=False, allow_testclient=False,
        )
        app = create_app(session=Session(OfflineRuntime(ws, "normal"), load_profile()),
                         hardware=hw, pin="remote-s0-fixture", lan_policy=policy)
        peer = PeerApp(app)
        client = TestClient(peer, base_url=scheme + "://192.0.2.2:8443")
        client.headers["Origin"] = scheme + "://192.0.2.2:8443"
        try:
            if login:
                response = client.post("/api/v1/auth/login", json={"pin": "remote-s0-fixture"})
                assert response.status_code == 200, response.text
            yield client, hw, runtime, peer
        finally:
            hw.stop()
            hw.wait_until_finished(6)
            client.close()


class RemoteScoutTests(unittest.TestCase):
    def test_default_disabled_despite_pin_ip_and_motion_windows(self):
        with fixture(enabled="0") as (client, hw, runtime, peer):
            for path in ("overview", "hardware/scenarios"):
                info = client.get("/api/v1/" + path).json()
                self.assertFalse(info["local_operator"])
                self.assertFalse(info["remote_s0_start_allowed"])
                self.assertFalse(info["drive_window"])
                self.assertFalse(info["motion_window"])
            self.assertEqual(client.post("/api/v1/hardware/start", json=START).status_code, 403)
            self.assertEqual(runtime.calls, [])

    def test_enabled_without_named_clients_is_closed(self):
        with fixture(clients="") as (client, hw, runtime, peer):
            self.assertFalse(client.get("/api/v1/overview").json()["remote_s0_start_allowed"])
            self.assertEqual(client.post("/api/v1/hardware/start", json=START).status_code, 403)
            self.assertEqual(runtime.calls, [])

    def test_named_client_starts_real_session_with_mock_hardware_and_static_worker(self):
        with fixture() as (client, hw, runtime, peer):
            for path in ("overview", "hardware/scenarios"):
                info = client.get("/api/v1/" + path).json()
                self.assertTrue(info["remote_s0_start_allowed"])
                self.assertFalse(info["local_operator"])
                self.assertFalse(info["motion_window"])
                self.assertFalse(info["drive_window"])
            self.assertEqual(client.post("/api/v1/hardware/start", json=START).status_code, 202)
            deadline = time.monotonic() + 5
            while hw.phase not in ("RUNNING", "ERROR") and time.monotonic() < deadline:
                time.sleep(.02)
            self.assertEqual(hw.phase, "RUNNING", hw.error)
            self.assertFalse(hw.settings.enable_motion)
            self.assertEqual(runtime.manual_gate, "0")
            self.assertFalse(hw.safety["motion_allowed"])
            for endpoint in ("hardware/teleop", "chassis/teleop"):
                for action in ("acquire", "drive"):
                    result = client.post("/api/v1/" + endpoint, json={
                        "action": action, "run_id": hw.run_id, "linear": .25, "deadman": True,
                    })
                    self.assertEqual(result.status_code, 409, result.text)
            with self.assertRaisesRegex(RuntimeError, "遥控未放行"):
                hw._ipc("acquire")
            samples = [json.loads(line) for line in (runtime.workspace / "output.jsonl").read_text().splitlines()]
            self.assertGreater(len(samples), 1)
            self.assertTrue(all(sample == [0, 0] for sample in samples))
            print("static-worker-witness: gate=0, samples=%d, nonzero=0, HTTP hardware/chassis and IPC acquire rejected" % len(samples))
            self.assertEqual(client.post("/api/v1/estop").status_code, 200)
            self.assertEqual(client.post("/api/v1/hardware/stop").status_code, 202)

    def test_motion_enable_is_rejected_even_when_host_motion_window_is_open(self):
        with fixture() as (client, hw, runtime, peer):
            response = client.post("/api/v1/hardware/start", json=dict(START, enable_motion=True))
            self.assertEqual(response.status_code, 403)
            self.assertIn("非零", response.text)
            self.assertEqual(runtime.calls, [])

    def test_static_window_and_per_start_confirmation_still_required(self):
        with fixture(static="0") as (client, hw, runtime, peer):
            self.assertEqual(client.post("/api/v1/hardware/start", json=START).status_code, 403)
            self.assertFalse(client.get("/api/v1/overview").json()["remote_s0_start_allowed"])
            self.assertEqual(runtime.calls, [])
        with fixture() as (client, hw, runtime, peer):
            self.assertEqual(client.post("/api/v1/hardware/start", json=dict(START, confirm_drive=False)).status_code, 409)
            self.assertEqual(runtime.calls, [])

    def test_preflight_failure_preserves_rollback_and_zero_starts(self):
        with fixture(failure="preflight") as (client, hw, runtime, peer):
            self.assertEqual(client.post("/api/v1/hardware/start", json=START).status_code, 202)
            hw.wait_until_finished(4)
            self.assertEqual(hw.phase, "ERROR")
            self.assertEqual(runtime.calls, [])
            self.assertFalse(hw.settings.enable_motion)

    def test_session_mutex_still_blocks_start(self):
        with fixture() as (client, hw, runtime, peer):
            marker = object()
            hw.worker = marker
            try:
                result = client.post("/api/v1/hardware/start", json=START)
                self.assertEqual(result.status_code, 409)
                self.assertEqual(runtime.calls, [])
            finally:
                hw.worker = None

    def test_unlisted_client_and_untrusted_subnet_cannot_start(self):
        with fixture() as (client, hw, runtime, peer):
            for address in ("192.0.2.21", "198.51.100.20"):
                with self.subTest(address=address):
                    peer.peer = address
                    self.assertEqual(client.post("/api/v1/hardware/start", json=START).status_code, 403)
            self.assertEqual(runtime.calls, [])

    def test_authentication_and_exact_same_origin_are_required(self):
        with fixture(login=False) as (client, hw, runtime, peer):
            self.assertEqual(client.post("/api/v1/hardware/start", json=START).status_code, 401)
        with fixture() as (client, hw, runtime, peer):
            for headers in ({"Origin": "https://192.0.2.2:9443"}, {"Origin": "http://192.0.2.2:8443"},
                            {"Host": "evil.example:8443"}, {"Sec-Fetch-Site": "cross-site"}):
                with self.subTest(headers=headers):
                    self.assertEqual(client.post("/api/v1/hardware/start", json=START, headers=headers).status_code, 403)
            client.headers.pop("Origin")
            self.assertEqual(client.post("/api/v1/hardware/start", json=START).status_code, 403)
            self.assertEqual(runtime.calls, [])

    def test_plain_http_or_local_mode_cannot_use_remote_opt_in(self):
        for options in ({"scheme": "http"}, {"mode": "local"}):
            with self.subTest(options=options), fixture(**options) as (client, hw, runtime, peer):
                self.assertFalse(client.get("/api/v1/overview").json()["remote_s0_start_allowed"])
                self.assertEqual(client.post("/api/v1/hardware/start", json=START).status_code, 403)
                self.assertEqual(runtime.calls, [])

    def test_spoofed_forwarded_peer_does_not_grant_permission(self):
        with fixture() as (client, hw, runtime, peer):
            peer.peer = "192.0.2.21"
            for target in ("192.0.2.20", "127.0.0.1"):
                result = client.post("/api/v1/hardware/start", json=START, headers={
                    "X-Forwarded-For": target, "X-Forwarded-Proto": "https",
                })
                self.assertEqual(result.status_code, 403)
            self.assertEqual(runtime.calls, [])

    def test_trusted_proxy_uses_verified_client_not_proxy_for_allowlist(self):
        with fixture(trusted_proxies=("127.0.0.1",)) as (client, hw, runtime, peer):
            peer.peer = "127.0.0.1"
            info = client.get("/api/v1/overview", headers={
                "X-Forwarded-For": "192.0.2.20", "X-Forwarded-Proto": "https",
            }).json()
            self.assertTrue(info["remote_s0_start_allowed"])
            self.assertFalse(info["local_operator"])
            self.assertFalse(info["motion_window"])
            result = client.post("/api/v1/hardware/start", json=START, headers={
                "X-Forwarded-For": "192.0.2.21", "X-Forwarded-Proto": "https",
            })
            self.assertEqual(result.status_code, 403)
            self.assertEqual(runtime.calls, [])

    def test_s1_nav_reset_and_takeover_remain_local_only(self):
        with fixture() as (client, hw, runtime, peer):
            cases = [
                ("hardware/start", {"scenario": "s1", "confirm_drive": True}),
                ("nav_slam/s2/start", {"use_scout": True, "confirm_drive": True}),
                ("nav_slam/s4/start", {"confirm_drive": True}),
                ("hardware/control", {"action": "reset", "run_id": "x"}),
                ("nav_slam/control", {"action": "reset", "run_id": "x"}),
                ("conflicts/takeover", {"confirm": True, "targets": [{"pid": 99999, "start_time": 12345}]}),
            ]
            for path, payload in cases:
                with self.subTest(path=path):
                    self.assertEqual(client.post("/api/v1/" + path, json=payload).status_code, 403)
            self.assertEqual(runtime.calls, [])

    def test_local_operator_identity_and_existing_motion_gate_are_unchanged(self):
        with fixture(enabled="0") as (client, hw, runtime, peer):
            peer.peer = "127.0.0.1"
            info = client.get("/api/v1/hardware/scenarios").json()
            self.assertTrue(info["local_operator"])
            self.assertTrue(info["drive_window"])
            self.assertTrue(info["motion_window"])
            self.assertFalse(info["remote_s0_start_allowed"])
            with patch.object(hw, "start", return_value={"local": True}) as start:
                result = client.post("/api/v1/hardware/start", json=dict(START, enable_motion=True))
                self.assertEqual(result.status_code, 202)
                self.assertTrue(start.call_args.args[0].enable_motion)

    def test_invalid_named_client_configuration_fails_closed(self):
        for value in ("0.0.0.0", "127.0.0.1", "192.0.2.0/24", "*", "robot.example"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                with fixture(clients=value):
                    self.fail("invalid configuration accepted")


class RemoteScoutStartupTests(unittest.TestCase):
    run_start = startup_fixture.StartupProfileTest.run_start

    def setUp(self):
        startup_fixture.StartupProfileTest.setUp(self)
        self.recorder.write_text(self.recorder.read_text().replace(
            'keys = ("ROS_HOSTNAME"',
            'keys = ("CONSOLE_SCOUT_REMOTE_CONTROL", "CONSOLE_SCOUT_REMOTE_CLIENTS", '
            '"CONSOLE_SCOUT_STATIC_WINDOW", "CONSOLE_SCOUT_MOTION_WINDOW", "ROS_HOSTNAME"'))

    def test_remote_arguments_are_passed_without_enabling_motion_or_static(self):
        result, rows = self.run_start("--allow-remote-chassis", "--remote-chassis-client", "192.0.2.20",
                                      wrapper=False, CONSOLE_PYTHON=str(self.recorder))
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual([row["role"] for row in rows], ["web"])
        env = rows[-1]["env"]
        self.assertEqual(env["CONSOLE_SCOUT_REMOTE_CONTROL"], "1")
        self.assertEqual(env["CONSOLE_SCOUT_REMOTE_CLIENTS"], "192.0.2.20")
        self.assertIsNone(env["CONSOLE_SCOUT_STATIC_WINDOW"])
        self.assertIsNone(env["CONSOLE_SCOUT_MOTION_WINDOW"])

    def test_environment_and_repeated_exact_clients_are_preserved(self):
        result, rows = self.run_start("--remote-chassis-client", "192.0.2.21", wrapper=False,
                                      CONSOLE_SCOUT_REMOTE_CONTROL="1",
                                      CONSOLE_SCOUT_REMOTE_CLIENTS="192.0.2.20")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(rows[-1]["env"]["CONSOLE_SCOUT_REMOTE_CLIENTS"], "192.0.2.20,192.0.2.21")

    def test_missing_or_invalid_client_stops_before_can_and_web(self):
        for args in (("--allow-remote-chassis",), ("--allow-remote-chassis", "--remote-chassis-client", "192.0.2.0/24"),
                     ("--allow-remote-chassis", "--remote-chassis-client", "0.0.0.0")):
            with self.subTest(args=args):
                result, rows = self.run_start(*args)
                self.assertNotEqual(result.returncode, 0)
                self.assertEqual(rows, [])


if __name__ == "__main__":
    unittest.main()
