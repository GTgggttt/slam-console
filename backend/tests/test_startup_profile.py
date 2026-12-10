"""Check startup argv/environment and sudo ordering without serving or touching CAN."""
import json
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path


CONSOLE = Path(__file__).resolve().parents[2]
RECORDER = """#!/usr/bin/python3
import json, os, sys
from pathlib import Path
role = "sudo" if Path(sys.argv[0]).name == "sudo" else (
    "can" if sys.argv[1].endswith("configure_can0.py") else "web"
)
keys = ("ROS_HOSTNAME", "ROS_MASTER_URI", "ROS_IP", "CONSOLE_HOST",
        "CONSOLE_CAN_INSPECTION_PROFILE", "CONSOLE_ALLOWED_HOSTS", "CONSOLE_TRUSTED_CIDRS")
with open(os.environ["QA_START_LOG"], "a") as stream:
    stream.write(json.dumps({"role": role, "argv": sys.argv[1:],
                            "cwd": os.getcwd(), "env": {key: os.environ.get(key) for key in keys}}) + "\\n")
code = os.environ.get("QA_CAN_EXIT", "0") if role == "can" else os.environ.get("QA_SUDO_EXIT", "0")
raise SystemExit(int(code) if role != "web" else 0)
"""


class StartupProfileTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix="console-start-profile-")
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.console = self.root / "console"
        (self.console / "backend").mkdir(parents=True)
        (self.console / "scripts").mkdir()
        (self.root / "bin").mkdir()
        (self.root / "data/certs").mkdir(parents=True)
        for name in ("start_console.sh", "start_robot.sh"):
            shutil.copyfile(CONSOLE / name, self.console / name)
        for name in ("console-lan.crt", "console-lan.key"):
            (self.root / "data/certs" / name).write_text("fixture only")
        self.recorder = self.root / "bin/python-recorder"
        self.recorder.write_text(RECORDER)
        self.recorder.chmod(0o755)
        (self.root / "bin/sudo").write_text(RECORDER)
        (self.root / "bin/sudo").chmod(0o755)
        fake_ip = self.root / "bin/ip"
        fake_ip.write_text(
            "#!/bin/sh\nprintf '%s\\n' "
            """'[{"ifname":"wlp4s0","addr_info":[{"family":"inet","scope":"global","local":"192.0.2.2","prefixlen":24}]}]'\n"""
        )
        fake_ip.chmod(0o755)
        self.log = self.root / "record.jsonl"

    def run_start(self, *args, wrapper=True, **changes):
        env = {key: value for key, value in os.environ.items()
               if not key.startswith(("CONSOLE_", "UVICORN_", "ROS_", "QA_"))}
        env.update(
            PATH=str(self.root / "bin") + ":" + env["PATH"],
            CONSOLE_PIN="fixture-pin", CONSOLE_PYTHON=str(self.recorder),
            QA_START_LOG=str(self.log),
        )
        env.update(changes)
        entry = self.console / ("start_robot.sh" if wrapper else "start_console.sh")
        result = subprocess.run(["bash", str(entry), *args], cwd=self.root, env=env,
                                capture_output=True, text=True, timeout=8)
        rows = [json.loads(line) for line in self.log.read_text().splitlines()] if self.log.exists() else []
        return result, rows

    def test_profile_matches_daily_command_and_clears_inherited_addresses(self):
        result, rows = self.run_start(
            ROS_HOSTNAME="old-host", CONSOLE_HOST="0.0.0.0",
            CONSOLE_ALLOWED_HOSTS="old.invalid", CONSOLE_TRUSTED_CIDRS="198.51.100.0/24",
            ROS_MASTER_URI="http://old-host:11311", ROS_IP="198.51.100.2",
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual([row["role"] for row in rows], ["can", "web"])
        web = rows[-1]
        self.assertEqual(web["env"]["ROS_MASTER_URI"], "http://127.0.0.1:11311")
        self.assertEqual(web["env"]["ROS_IP"], "127.0.0.1")
        self.assertIsNone(web["env"]["ROS_HOSTNAME"])
        self.assertIsNone(web["env"]["CONSOLE_HOST"])
        self.assertEqual(web["env"]["CONSOLE_CAN_INSPECTION_PROFILE"], "scout-mini-v2")
        self.assertEqual(web["env"]["CONSOLE_ALLOWED_HOSTS"], "127.0.0.1,localhost,192.0.2.2")
        self.assertEqual(web["env"]["CONSOLE_TRUSTED_CIDRS"], "127.0.0.0/8,::1/128,192.0.2.0/24")
        argv = web["argv"]
        for flag, value in (("--host", "192.0.2.2"), ("--port", "8443"), ("--workers", "1")):
            self.assertEqual(argv[argv.index(flag) + 1], value)
        self.assertEqual(Path(argv[argv.index("--ssl-certfile") + 1]).resolve(),
                         self.root / "data/certs/console-lan.crt")
        self.assertEqual(Path(web["cwd"]), self.console / "backend")

    def test_missing_privilege_only_elevates_can_helper_before_web(self):
        result, rows = self.run_start(QA_CAN_EXIT="77")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual([row["role"] for row in rows], ["can", "sudo", "web"])
        self.assertEqual(rows[1]["argv"], ["/usr/bin/python3",
                         str(self.console / "scripts/configure_can0.py"), "--if-present"])

    def test_can_fault_never_prompts_for_sudo_or_starts_web(self):
        result, rows = self.run_start(QA_CAN_EXIT="1")
        self.assertEqual(result.returncode, 1)
        self.assertEqual([row["role"] for row in rows], ["can"])

    def test_sudo_failure_stops_startup(self):
        result, rows = self.run_start(QA_CAN_EXIT="77", QA_SUDO_EXIT="1")
        self.assertEqual(result.returncode, 1)
        self.assertEqual([row["role"] for row in rows], ["can", "sudo"])

    def test_invalid_tls_and_lan_configuration_fail_before_can(self):
        for args in (
            ("--tls-key", "missing.key"),
            ("--lan-interface", "eno1"),
        ):
            with self.subTest(args=args):
                result, rows = self.run_start(*args)
                self.assertNotEqual(result.returncode, 0)
                self.assertEqual(rows, [])
        result, rows = self.run_start(UVICORN_WORKERS="2")
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(rows, [])

    def test_extra_options_override_daily_defaults(self):
        result, rows = self.run_start("--port", "9443")
        self.assertEqual(result.returncode, 0, result.stderr)
        argv = rows[-1]["argv"]
        self.assertEqual(argv[argv.index("--port") + 1], "9443")

    def test_original_local_entry_does_not_require_can(self):
        result, rows = self.run_start(wrapper=False)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual([row["role"] for row in rows], ["web"])
        argv = rows[0]["argv"]
        self.assertEqual(argv[argv.index("--host") + 1], "127.0.0.1")
        self.assertNotIn("--ssl-certfile", argv)

    def test_auto_detects_non_wlp4s0_wifi_and_skips_lidar_docker_vpn(self):
        fake_ip = self.root / "bin/ip"
        fake_ip.write_text(
            "#!/bin/sh\n"
            "if [ \"$6\" = \"wlp0s20f3\" ]; then\n"
            "  printf '%s\\n' '[{\"ifname\":\"wlp0s20f3\",\"operstate\":\"UP\",\"flags\":[\"UP\",\"LOWER_UP\"],"
            "\"addr_info\":[{\"family\":\"inet\",\"scope\":\"global\",\"local\":\"10.201.7.234\",\"prefixlen\":16}]}]'\n"
            "else\n"
            "  printf '%s\\n' '["
            "{\"ifname\":\"lo\",\"operstate\":\"UNKNOWN\",\"flags\":[\"LOOPBACK\",\"UP\"],"
            "\"addr_info\":[{\"family\":\"inet\",\"scope\":\"host\",\"local\":\"127.0.0.1\",\"prefixlen\":8}]},"
            "{\"ifname\":\"enp89s0\",\"operstate\":\"UP\",\"flags\":[\"UP\",\"LOWER_UP\"],"
            "\"addr_info\":[{\"family\":\"inet\",\"scope\":\"global\",\"local\":\"192.168.1.102\",\"prefixlen\":24}]},"
            "{\"ifname\":\"wlp0s20f3\",\"operstate\":\"UP\",\"flags\":[\"UP\",\"LOWER_UP\"],"
            "\"addr_info\":[{\"family\":\"inet\",\"scope\":\"global\",\"local\":\"10.201.7.234\",\"prefixlen\":16}]},"
            "{\"ifname\":\"docker0\",\"operstate\":\"DOWN\",\"flags\":[\"NO-CARRIER\",\"UP\"],"
            "\"addr_info\":[{\"family\":\"inet\",\"scope\":\"global\",\"local\":\"172.17.0.1\",\"prefixlen\":16}]},"
            "{\"ifname\":\"Mihomo\",\"operstate\":\"UNKNOWN\",\"flags\":[\"POINTOPOINT\",\"UP\"],"
            "\"addr_info\":[{\"family\":\"inet\",\"scope\":\"global\",\"local\":\"198.18.0.1\",\"prefixlen\":30}]}"
            "]'\n"
            "fi\n"
        )
        fake_ip.chmod(0o755)

        result, rows = self.run_start()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("wlp0s20f3", result.stderr)
        self.assertEqual([row["role"] for row in rows], ["can", "web"])
        web = rows[-1]
        self.assertEqual(web["argv"][web["argv"].index("--host") + 1], "10.201.7.234")
        self.assertEqual(web["env"]["CONSOLE_ALLOWED_HOSTS"], "127.0.0.1,localhost,10.201.7.234")
        self.assertEqual(web["env"]["CONSOLE_TRUSTED_CIDRS"], "127.0.0.0/8,::1/128,10.201.0.0/16")

    def test_no_active_wifi_fails_before_can_unless_explicitly_overridden(self):
        fake_ip = self.root / "bin/ip"
        fake_ip.write_text(
            "#!/bin/sh\n"
            "printf '%s\\n' '["
            "{\"ifname\":\"enp89s0\",\"operstate\":\"UP\",\"flags\":[\"UP\",\"LOWER_UP\"],"
            "\"addr_info\":[{\"family\":\"inet\",\"scope\":\"global\",\"local\":\"192.168.1.102\",\"prefixlen\":24}]}"
            "]'\n"
        )
        fake_ip.chmod(0o755)

        result, rows = self.run_start()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("未检测到", result.stderr)
        self.assertEqual(rows, [])


if __name__ == "__main__":
    unittest.main()
