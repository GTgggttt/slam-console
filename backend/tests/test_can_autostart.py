"""Exercise the privileged helper using only mocked ip commands."""
import importlib.util
import io
import json
import runpy
import subprocess
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from unittest.mock import patch


SCRIPT = Path(__file__).resolve().parents[2] / "scripts/configure_can0.py"
SPEC = importlib.util.spec_from_file_location("configure_can0", SCRIPT)
helper = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(helper)


def link(*, up=False, bitrate=None, state="STOPPED", kind="can"):
    return {
        "flags": ["UP"] if up else [],
        "linkinfo": {"info_kind": kind, "info_data": {
            "state": state, "bittiming": {"bitrate": bitrate},
        }},
    }


def response(value):
    return subprocess.CompletedProcess([], 0, stdout=json.dumps([value]), stderr="")


class CanAutostartTest(unittest.TestCase):
    def test_ready_interface_is_not_reconfigured(self):
        ready = link(up=True, bitrate=500000, state="ERROR-ACTIVE")
        with patch.object(helper.subprocess, "run", return_value=response(ready)) as run:
            helper.configure()
        self.assertEqual(run.call_count, 1)
        self.assertNotIn("set", run.call_args.args[0])

    def test_down_interface_configured_then_verified_and_next_run_skips(self):
        ready = link(up=True, bitrate=500000, state="ERROR-ACTIVE")
        results = [response(link()), response(link()), response(link()), response(ready), response(ready)]
        with patch.object(helper.os, "geteuid", return_value=0):
            with patch.object(helper.subprocess, "run", side_effect=results) as run:
                helper.configure()
                helper.configure()
        commands = [call.args[0] for call in run.call_args_list]
        self.assertEqual(commands[1], [helper.IP, "link", "set", "dev", "can0", "type", "can", "bitrate", "500000"])
        self.assertEqual(commands[2], [helper.IP, "link", "set", "dev", "can0", "up"])
        self.assertEqual(sum("set" in command for command in commands), 2)

    def test_down_already_configured_only_needs_up(self):
        ready = link(up=True, bitrate=500000, state="ERROR-ACTIVE")
        with patch.object(helper.os, "geteuid", return_value=0):
            with patch.object(helper.subprocess, "run", side_effect=[
                response(link(bitrate=500000)), response(link()), response(ready),
            ]) as run:
                helper.configure()
        commands = [call.args[0] for call in run.call_args_list]
        self.assertEqual([command for command in commands if "set" in command],
                         [[helper.IP, "link", "set", "dev", "can0", "up"]])

    def test_up_wrong_bitrate_or_bus_error_never_resets_active_link(self):
        for current in (
            link(up=True, bitrate=250000, state="ERROR-ACTIVE"),
            link(up=True, bitrate=500000, state="BUS-OFF"),
            link(up=True, bitrate=500000, state="ERROR-PASSIVE"),
        ):
            with self.subTest(current=current):
                with patch.object(helper.subprocess, "run", return_value=response(current)) as run:
                    with self.assertRaisesRegex(RuntimeError, "尚未就绪"):
                        helper.configure()
                self.assertEqual(run.call_count, 1)

    def test_missing_or_non_can_device_cannot_be_changed(self):
        with patch.object(helper.subprocess, "run", return_value=response(link(kind="vcan"))) as run:
            with self.assertRaisesRegex(RuntimeError, "物理 CAN"):
                helper.configure()
        self.assertEqual(run.call_count, 1)
        with patch.object(helper.subprocess, "run", side_effect=subprocess.CalledProcessError(
            1, [], stderr='Device "can0" does not exist.',
        )) as run:
            with self.assertRaises(subprocess.CalledProcessError):
                helper.configure()
        self.assertEqual(run.call_count, 1)

    def test_permission_failure_and_invalid_final_state_are_reported(self):
        with patch.object(helper.os, "geteuid", return_value=1000):
            with patch.object(helper.subprocess, "run", return_value=response(link())) as run:
                with self.assertRaisesRegex(PermissionError, "管理员权限"):
                    helper.configure()
            self.assertEqual(run.call_count, 1)
        with patch.object(helper.os, "geteuid", return_value=0):
            with patch.object(helper.subprocess, "run", side_effect=[
                response(link()), response(link()), response(link()),
                response(link(up=True, bitrate=500000, state="BUS-OFF")),
            ]):
                with self.assertRaisesRegex(RuntimeError, "BUS-OFF"):
                    helper.configure()

    def test_configuration_failure_stops_before_up(self):
        with patch.object(helper.os, "geteuid", return_value=0):
            with patch.object(helper.subprocess, "run", side_effect=[
                response(link()), subprocess.CalledProcessError(2, [], stderr="busy"),
            ]) as run:
                with self.assertRaises(subprocess.CalledProcessError):
                    helper.configure()
            self.assertEqual(run.call_count, 2)


    def test_cli_distinguishes_permission_needed_from_bus_fault(self):
        with patch.object(helper.os, "geteuid", return_value=1000):
            with patch.object(helper.subprocess, "run", return_value=response(link())):
                with patch("sys.argv", [str(SCRIPT)]), redirect_stderr(io.StringIO()):
                    with self.assertRaises(SystemExit) as exit_status:
                        runpy.run_path(str(SCRIPT), run_name="__main__")
        self.assertEqual(exit_status.exception.code, 77)

    def test_if_present_without_device_exits_before_running_ip(self):
        with patch("pathlib.Path.exists", return_value=False):
            with patch.object(helper.subprocess, "run") as run:
                with patch("sys.argv", [str(SCRIPT), "--if-present"]), redirect_stdout(io.StringIO()):
                    runpy.run_path(str(SCRIPT), run_name="__main__")
        run.assert_not_called()


if __name__ == "__main__":
    unittest.main()
