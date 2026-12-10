import fcntl
import errno
import json
import os
import shutil
import subprocess
import sys
import tempfile
import textwrap
import time
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

import yaml
from fastapi.testclient import TestClient
from pydantic import ValidationError

from app.assets import archive_run, binary_pcd_points, prepare_target, preserve_previous
from app.config import RvizSettings, Settings, WORKSPACE, load_profile
from app.config_gen import write_mapping_config, write_rviz_config
from app.main import create_app
from app.ros_probe import Samples
from app.session import Session


PCD_HEADER = b"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n"

SIMULATOR = r"""
import json
import signal
import sys
import time
import os
from pathlib import Path

role, workspace, behavior = sys.argv[1:]
workspace = Path(workspace)
events = workspace / 'events'

def event(name):
    with events.open("a") as log:
        log.write("{} {}\n".format(name, role))

def stop(*_):
    event('stop')
    if role == 'mapping':
        if os.environ['S3_TEST_SAVE_PCD'] == '1' and behavior != 'no_pcd':
            payload = bytes(7) if behavior == 'partial' else bytes(12)
            (workspace / 'src/FAST_LIO/PCD/scans.pcd').write_bytes(%r + payload)
        if os.environ['S3_TEST_POSE_LOG'] == '1':
            (workspace / 'src/FAST_LIO/Log/mat_out.txt').write_text('0 pose\n')
    (workspace / role).unlink(missing_ok=True)
    sys.exit(0)

signal.signal(signal.SIGINT, signal.SIG_IGN if behavior == 'timeout' and role == 'mapping' else stop)
signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
event('start')
if role == 'rviz':
    print('\x1b[33mRViz ready\x1b[0m')
if role == 'imu' and behavior == 'fail_imu':
    sys.exit(7)
(workspace / role).touch()
while True:
    if role == 'probe':
        states = {topic: {"ready": (workspace / stage).exists(), "hz": 10, "age": 0, "count": 4}
                  for topic, stage in {"/rslidar_points":"lidar", "/imu/data":"imu",
                    "/points_fastlio":"adapter", "/Odometry":"mapping",
                    "/cloud_registered":"mapping"}.items()}
        print(json.dumps({"topics": states, "tf": (workspace / "mapping").exists()}), flush=True)
    time.sleep(.05)
""" % PCD_HEADER


class OfflineRuntime:
    def __init__(self, workspace, behavior):
        self.workspace = workspace
        self.behavior = behavior
        self.processes = []

    def preflight(self, settings):
        return self.behavior != "blocked", "串口不可用" if self.behavior == "blocked" else "模拟预检通过"

    def master_online(self):
        return self.behavior == "external" or (self.workspace / "master").exists()

    def command(self, name):
        return [sys.executable, "-u", "-c", textwrap.dedent(SIMULATOR),
                name, str(self.workspace), self.behavior]

    def master_command(self):
        return self.command("master")

    def prepare_config(self, cfg_dir, settings):
        effective = write_mapping_config(WORKSPACE, cfg_dir, settings.mapping)
        self.make_rviz_config(cfg_dir / "runtime.rviz", settings.rviz)
        return effective

    def make_rviz_config(self, path, settings):
        write_rviz_config(WORKSPACE, path, settings)

    def stage_commands(self, settings, cfg_dir):
        return {name: self.command(name) for name in ("probe", "lidar", "imu", "adapter", "mapping")}

    def rviz_command(self, config):
        return self.command("rviz")

    def spawn(self, command, settings, log_directory):
        env = dict(os.environ, S3_TEST_SAVE_PCD=str(int(settings.mapping.save_pcd)),
                   S3_TEST_POSE_LOG=str(int(settings.mapping.save_pose_log)))
        child = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                 text=True, start_new_session=True, env=env)
        self.processes.append(child)
        return child


class S3Tests(unittest.TestCase):
    def setUp(self):
        self.use_temp_dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.use_temp_dir.cleanup)
        self.workspace = Path(self.use_temp_dir.name)
        (self.workspace / "src/FAST_LIO/PCD").mkdir(parents=True)
        (self.workspace / "src/FAST_LIO/Log").mkdir()

    def session(self, behavior="normal"):
        runtime = OfflineRuntime(self.workspace, behavior)
        profile = replace(load_profile(), startup_timeout=3, minimum_free_bytes=0)
        session = Session(runtime, profile, mapping_stop_timeout=0.2 if behavior == "timeout" else 3)
        self.addCleanup(session.wait_until_finished, 15)
        self.addCleanup(session.stop)
        return session

    def wait_for(self, session, phase):
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            snapshot = session.snapshot()
            if snapshot["phase"] == phase:
                return snapshot
            if snapshot["phase"] == "ERROR":
                self.fail(snapshot)
            time.sleep(0.025)
        self.fail(session.snapshot())

    def events(self):
        return (self.workspace / "events").read_text().splitlines()

    def test_preflight_blocked_before_spawning(self):
        session = self.session("blocked")
        session.start(session.settings)
        state = self.wait_for(session, "ERROR")
        self.assertIn("串口不可用", state["error"])
        self.assertEqual([], session.runtime.processes)

    def test_existing_resource_lock_blocks_a_second_session(self):
        session = self.session()
        lock = self.workspace / "data/logs/fastlio2/start.lock"
        lock.parent.mkdir(parents=True)
        with lock.open("w") as owner:
            fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
            session.start(session.settings)
            state = self.wait_for(session, "ERROR")
            self.assertIn("资源锁", state["error"])
            self.assertEqual([], session.runtime.processes)

    def test_mid_start_failure_rolls_back_in_reverse_order(self):
        session = self.session("fail_imu")
        session.start(session.settings)
        state = self.wait_for(session, "ERROR")
        self.assertIn("imu 已退出", state["error"])
        self.assertNotIn("start adapter", self.events())
        self.assertEqual(["stop lidar", "stop probe", "stop master"],
                         [event for event in self.events() if event.startswith("stop")])
        self.assertTrue(all(process.poll() is not None for process in session.runtime.processes))

    def test_normal_stop_validates_and_archives_new_pcd(self):
        old = self.workspace / "src/FAST_LIO/PCD/scans.pcd"
        old.write_bytes(b"previous")
        session = self.session()
        session.start(session.settings)
        running = self.wait_for(session, "RUNNING")
        self.assertTrue(running["tf"])
        session.stop()
        state = self.wait_for(session, "IDLE")
        self.assertEqual(1, binary_pcd_points(Path(state["map_path"])))
        self.assertEqual("saved", state["save_status"])
        manifest = json.loads(Path(state["manifest_path"]).read_text())
        self.assertEqual(4, manifest["effective_ros_params"]["point_filter_num"])
        self.assertEqual(64, len(manifest["artifacts"][0]["sha256"]))
        self.assertFalse(old.exists())
        previous = self.workspace / "data/maps/fastlio" / (running["run_id"] + "_before_start")
        self.assertEqual(b"previous", (previous / "scans.pcd").read_bytes())
        self.assertEqual(["stop mapping", "stop adapter", "stop imu", "stop lidar",
                          "stop probe", "stop master"],
                         [event for event in self.events() if event.startswith("stop")])

    def test_write_timeout_fails_without_publishing_map(self):
        session = self.session("timeout")
        session.start(session.settings)
        self.wait_for(session, "RUNNING")
        session.stop()
        state = self.wait_for(session, "ERROR")
        self.assertIn("mapping 正常停止超时", state["error"])
        self.assertIsNone(state["map_path"])
        self.assertIn("stop lidar", self.events())

    def test_partial_pcd_is_rejected_and_retained(self):
        session = self.session("partial")
        session.start(session.settings)
        self.wait_for(session, "RUNNING")
        session.stop()
        state = self.wait_for(session, "ERROR")
        self.assertIn("数据长度", state["error"])
        self.assertTrue((self.workspace / "src/FAST_LIO/PCD/scans.pcd").is_file())
        self.assertIsNone(state["map_path"])

    def test_external_master_is_never_spawned_or_stopped(self):
        session = self.session("external")
        session.start(session.settings)
        self.wait_for(session, "RUNNING")
        session.stop()
        self.wait_for(session, "IDLE")
        self.assertNotIn("start master", self.events())
        self.assertNotIn("stop master", self.events())

    def test_archive_refuses_existing_run_destination(self):
        prepared = preserve_previous(self.workspace, "test")
        source = self.workspace / "src/FAST_LIO/PCD/scans.pcd"
        source.write_bytes(PCD_HEADER + bytes(12))
        target = self.workspace / "data/maps/fastlio/test/scans.pcd"
        target.parent.mkdir(parents=True)
        target.write_bytes(b"previous")
        settings = load_profile().settings
        with self.assertRaises(FileExistsError):
            archive_run(self.workspace, "test", settings,
                        prepare_target(self.workspace, settings.output, ("data",), 0),
                        prepared, {})
        self.assertEqual(b"previous", target.read_bytes())
        self.assertTrue(source.is_file())

    def test_readiness_becomes_false_after_stream_stops(self):
        samples = Samples()
        for timestamp in (1.0, 1.1, 1.21):
            samples.add(timestamp)
        self.assertTrue(samples.snapshot(1.21, 3)["ready"])
        self.assertFalse(samples.snapshot(3.0, 3)["ready"])

    def test_http_api_requires_auth_and_valid_settings(self):
        session = self.session("blocked")
        app = create_app(session=session, pin="test-only-pin", frontend=self.workspace)
        with TestClient(app) as client:
            self.assertEqual(401, client.get("/api/v1/session").status_code)
            self.assertEqual(401, client.post("/api/v1/auth/login", json={"pin": "wrong"}).status_code)
            self.assertEqual(200, client.post("/api/v1/auth/login", json={"pin": "test-only-pin"}).status_code)
            self.assertTrue(client.get("/api/v1/auth/session").json()["authenticated"])
            self.assertEqual("IDLE", client.get("/api/v1/session").json()["phase"])
            overrides = dict(session.settings.model_dump(), imu_port="/dev/../etc/passwd")
            self.assertEqual(422, client.post("/api/v1/preflight", json=overrides).status_code)
            self.assertFalse(client.post("/api/v1/preflight", json=session.settings.model_dump()).json()["ok"])
            legacy_settings = session.settings.model_dump(exclude={"mapping", "output", "rviz"})
            accepted = client.post("/api/v1/session/start", json=legacy_settings)
            self.assertEqual(202, accepted.status_code)
            self.assertTrue(accepted.json()["settings"]["mapping"]["save_pcd"])
            self.assertEqual(3, len(client.get("/api/v1/scenarios/s3").json()["presets"]))
            self.assertEqual([], client.get("/api/v1/assets/recent").json()["archives"])
            with client.websocket_connect("/ws/v1/stream") as socket:
                self.assertEqual("session_state", socket.receive_json()["type"])

    def test_settings_refuse_non_device_path_and_invalid_network(self):
        with self.assertRaises(ValidationError):
            Settings(**dict(load_profile().settings.model_dump(), lidar_interface="--help"))

    def test_custom_archives_same_name_are_unique_and_listed(self):
        session = self.session()
        settings = Settings(**dict(session.settings.model_dump(),
            output={"output_dir": "data/lab", "map_name": "室内试验"},
            mapping={"filter_size_map": 0.2, "save_pose_log": True}))
        paths = []
        for _ in range(2):
            session.start(settings)
            self.wait_for(session, "RUNNING")
            session.stop()
            state = self.wait_for(session, "IDLE")
            path = Path(state["map_path"])
            paths.append(path)
            self.assertEqual(self.workspace / "data/lab", path.parent.parent)
            self.assertTrue(path.parent.name.startswith("室内试验-"))
            content = json.loads(Path(state["manifest_path"]).read_text())
            self.assertEqual(0.2, content["effective_ros_params"]["filter_size_map"])
            self.assertTrue((path.parent / "mat_out.txt").is_file())
        self.assertNotEqual(*paths)
        self.assertTrue(all(path.is_file() for path in paths))
        self.assertEqual(2, len(session.archives()))

    def test_disabled_pcd_preserves_manifest_and_success(self):
        session = self.session()
        settings = Settings(**dict(session.settings.model_dump(), mapping={"save_pcd": False}))
        session.start(settings)
        self.wait_for(session, "RUNNING")
        session.stop()
        state = self.wait_for(session, "IDLE")
        self.assertEqual("skipped", state["save_status"])
        self.assertIsNone(state["map_path"])
        content = json.loads(Path(state["manifest_path"]).read_text())
        self.assertFalse(content["effective_ros_params"]["pcd_save"]["pcd_save_en"])
        self.assertEqual([], content["artifacts"])

    def test_rviz_apply_keeps_mapping_and_master_and_cleans_page_log(self):
        session = self.session()
        session.start(session.settings)
        self.wait_for(session, "RUNNING")
        state = session.toggle_rviz()
        self.assertTrue(state["rviz"])
        identities = [session.children[name].pid for name in ("mapping", "master", "rviz")]
        changed = session.apply_rviz(RvizSettings(style="Points", point_size_px=6, decay_time=1.0))
        self.assertEqual(state["run_id"], changed["run_id"])
        self.assertTrue(changed["rviz"])
        self.assertEqual(identities[:2], [session.children[name].pid for name in ("mapping", "master")])
        self.assertNotEqual(identities[2], session.children["rviz"].pid)
        self.assertEqual(6, changed["settings"]["rviz"]["point_size_px"])
        session.stop()
        state = self.wait_for(session, "IDLE")
        content = json.loads(Path(state["manifest_path"]).read_text())
        self.assertEqual(2, len(content["rviz_revisions"]))
        display = yaml.safe_load(session.rviz_config.read_text())["Visualization Manager"]["Displays"]
        cloud = next(item for item in display if item.get("Topic") == "/cloud_registered")
        self.assertEqual("Points", cloud["Style"])
        self.assertEqual(6, cloud["Size (Pixels)"])
        self.assertTrue(any(line["line"] == "RViz ready" for line in state["logs"]))
        self.assertIn("\x1b[33m", (session.log_directory / "rviz.log").read_text())

    def test_output_whitelist_and_symlink_preflight(self):
        session = self.session()
        data = self.workspace / "data"
        data.mkdir()
        (data / "alias").symlink_to(self.workspace / "src", target_is_directory=True)
        for output in ("src", "console", "/mnt/unapproved", "data/alias/extra"):
            with self.subTest(output=output):
                settings = Settings(**dict(session.settings.model_dump(), output={"output_dir": output}))
                ok, detail = session.preflight(settings)
                self.assertFalse(ok, detail)
        self.assertEqual([], session.runtime.processes)

    def test_output_requires_available_space(self):
        session = self.session()
        with self.assertRaisesRegex(ValueError, "目标分区剩余空间不足"):
            prepare_target(self.workspace, session.settings.output, ("data",), 10 ** 30)

    def test_target_replacement_retains_source_and_skips_history(self):
        session = self.session()
        target = self.workspace / "data/removable"
        target.mkdir(parents=True)
        settings = Settings(**dict(session.settings.model_dump(), output={"output_dir": str(target)}))
        session.start(settings)
        self.wait_for(session, "RUNNING")
        target.rename(target.with_name("old_mount"))
        target.mkdir()
        session.stop()
        failed = self.wait_for(session, "ERROR")
        self.assertIn("挂载点已经变化", failed["error"])
        self.assertEqual([], session.archives())
        self.assertTrue((self.workspace / "src/FAST_LIO/PCD/scans.pcd").is_file())

    def test_copy_failure_never_publishes_partial_run(self):
        prepared = preserve_previous(self.workspace, "test")
        source = self.workspace / "src/FAST_LIO/PCD/scans.pcd"
        source.write_bytes(PCD_HEADER + bytes(12))
        settings = load_profile().settings
        target = prepare_target(self.workspace, settings.output, ("data",), 0)
        with patch("app.assets.os.link", side_effect=OSError(errno.EXDEV, "cross-device")), \
             patch("app.assets._rename_new", side_effect=OSError(errno.ENOSPC, "disk full")):
            with self.assertRaises(OSError):
                archive_run(self.workspace, "test", settings, target, prepared, {})
        self.assertEqual([], list(target.directory.iterdir()))
        self.assertEqual(1, binary_pcd_points(source))

    def test_preserved_previous_pcd_without_new_file_cannot_be_archived(self):
        source = self.workspace / "src/FAST_LIO/PCD/scans.pcd"
        previous_contents = PCD_HEADER + bytes([7]) * 12
        source.write_bytes(previous_contents)
        session = self.session("no_pcd")
        session.start(session.settings)
        self.wait_for(session, "RUNNING")
        session.stop()
        failed = self.wait_for(session, "ERROR")
        preserved = (self.workspace / "data/maps/fastlio" /
                     (failed["run_id"] + "_before_start") / source.name)
        self.assertEqual(previous_contents, preserved.read_bytes())
        self.assertFalse(source.exists())
        self.assertIn("本轮没有生成 scans.pcd", failed["error"])
        self.assertIsNone(failed["map_path"])

    def test_returned_hard_link_to_previous_pcd_is_rejected(self):
        self._check_returned_previous_pcd(os.link)

    def test_returned_byte_identical_copy_of_previous_pcd_is_rejected(self):
        self._check_returned_previous_pcd(shutil.copyfile)

    def _check_returned_previous_pcd(self, restore):
        source = self.workspace / "src/FAST_LIO/PCD/scans.pcd"
        previous_contents = PCD_HEADER + bytes([7]) * 12
        source.write_bytes(previous_contents)
        session = self.session("no_pcd")
        session.start(session.settings)
        running = self.wait_for(session, "RUNNING")
        destination = self.workspace / "data/maps/fastlio"
        preserved = destination / (running["run_id"] + "_before_start") / source.name
        self.assertFalse(source.exists())
        restore(preserved, source)
        future = time.time() + 86400
        os.utime(source, (future, future))
        session.stop()
        failed = self.wait_for(session, "ERROR")
        self.assertEqual("failed", failed["save_status"])
        self.assertIn("已隔离的前轮 PCD", failed["error"])
        self.assertIn(failed["error"], (session.log_directory / "archive-error.log").read_text())
        self.assertIsNone(failed["map_path"])
        self.assertIsNone(failed["manifest_path"])
        self.assertFalse((destination / running["run_id"]).exists())
        self.assertFalse((destination / ("." + running["run_id"] + ".partial")).exists())
        self.assertFalse((session.log_directory / "archive.json").exists())
        self.assertEqual([], session.archives())
        self.assertEqual(previous_contents, source.read_bytes())
        self.assertEqual(previous_contents, preserved.read_bytes())

    def test_new_pcd_with_rolled_back_mtime_keeps_its_archive(self):
        source = self.workspace / "src/FAST_LIO/PCD/scans.pcd"
        previous_contents = PCD_HEADER + bytes([7]) * 12
        source.write_bytes(previous_contents)
        session = self.session()
        session.start(session.settings)
        self.wait_for(session, "RUNNING")
        terminate = session._terminate

        def stop_with_clock_rollback(child, timeout, launch):
            stopped = terminate(child, timeout, launch)
            if child is session.children.get("mapping"):
                os.utime(source, (946684800, 946684800))
                session._add_log("mapping", "lidar loop back, clear buffer")
            return stopped

        with patch.object(session, "_terminate", side_effect=stop_with_clock_rollback):
            session.stop()
            state = self.wait_for(session, "IDLE")
        archived = Path(state["map_path"])
        preserved = archived.parent.parent / (state["run_id"] + "_before_start") / source.name
        self.assertEqual(946684800, archived.stat().st_mtime)
        self.assertEqual(PCD_HEADER + bytes(12), archived.read_bytes())
        self.assertEqual(previous_contents, preserved.read_bytes())
        self.assertTrue(json.loads(Path(state["manifest_path"]).read_text())["clock_events"])

    def test_old_pcd_archive_is_discoverable_without_manifest(self):
        path = self.workspace / "data/maps/fastlio/run01/scans.pcd"
        path.parent.mkdir(parents=True)
        path.write_bytes(PCD_HEADER + bytes(12))
        self.assertEqual("legacy", self.session().archives()[0]["status"])

    def test_s3_option_validation(self):
        defaults = load_profile().settings.model_dump()
        for option in ({"mapping": {"filter_size_map": float("nan")}},
                       {"mapping": {"blind": 2, "det_range": 1}},
                       {"mapping": {"point_filter_num": 0}},
                       {"output": {"map_name": "../demo"}},
                       {"rviz": {"style": "Untrusted Plugin"}}):
            with self.subTest(option=option), self.assertRaises(ValidationError):
                Settings(**dict(defaults, **option))


if __name__ == "__main__":
    unittest.main()
