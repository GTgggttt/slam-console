"""User decisions against temporary files, simulated children and isolated API only."""
import json
import os
import shutil
import tempfile
import threading
import time
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from fastapi.testclient import TestClient

from app.assets import archive_run, prepare_target, preserve_previous
from app.config import OutputSettings, load_profile
from app.fast_livo import S7Settings, archive_livo_run, preserve_livo_previous
from app.main import create_app
from app.nav_slam import NavSlamRuntime, NavSlamSession, publish_s2_archive, scan_2d_maps
from app.results import PendingResults
from app.session import Session
from app.vision import publish_vision_archive
from tests.test_s3 import OfflineRuntime, PCD_HEADER


class ResultDecisionTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix="result-decisions-")
        self.addCleanup(temporary.cleanup)
        self.workspace = Path(temporary.name)
        self.store = PendingResults(self.workspace)
        self.profile = replace(load_profile(), minimum_free_bytes=0, startup_timeout=3)
        self.target = prepare_target(self.workspace, OutputSettings(output_dir="data/maps/test"), ("data",), 0)

    def staged(self, run_id="s5_test", scenario="s5", has_trajectory=True):
        directory = self.workspace / "data/logs/console" / run_id
        directory.mkdir(parents=True)
        source = directory / "CameraTrajectory.txt"
        source.write_text("1 0 0 0 0 0 0 1\n" if has_trajectory else "# no poses\n")
        target = self.store.prepare(run_id, scenario, self.target)
        record = publish_vision_archive(scenario, run_id, None, target, [(source, "trajectory")], {})
        self.store.register(record)
        return record, directory, source

    def test_pending_survives_restart_and_only_save_enters_archives(self):
        record, directory, _ = self.staged()
        self.assertFalse((directory / "archive.json").exists())
        self.assertFalse(self.target.directory.exists())
        restarted = PendingResults(self.workspace)
        self.assertEqual(restarted.pending()[0]["run_id"], record["run_id"])
        saved = restarted.decide(record["run_id"], "save")
        self.assertEqual(saved["state"], "saved")
        manifest = Path(saved["record"]["manifest_path"])
        self.assertTrue(manifest.is_file())
        self.assertEqual(json.loads(manifest.read_text())["map_path"], saved["record"]["map_path"])
        self.assertTrue((directory / "archive.json").is_file())
        self.assertFalse(Path(record["manifest_path"]).exists())
        self.assertEqual(restarted.pending(), [])
        self.assertEqual(restarted.decide(record["run_id"], "save"), saved)
        with self.assertRaises(ValueError):
            restarted.decide(record["run_id"], "discard")

    def test_discard_preserves_history_logs_and_other_run(self):
        record, directory, source = self.staged()
        other, _, _ = self.staged("s6_other", "s6")
        history = self.workspace / "data/maps/history.pcd"
        history.parent.mkdir(parents=True)
        history.write_bytes(b"untouched")
        log = directory / "mapping.log"
        log.write_text("diagnostic\n")
        self.store.decide(record["run_id"], "discard")
        self.store.decide(record["run_id"], "discard")
        self.assertFalse(Path(record["manifest_path"]).exists())
        self.assertFalse((directory / "archive.json").exists())
        self.assertEqual(history.read_bytes(), b"untouched")
        self.assertTrue(source.is_file())  # Store cannot delete arbitrary producer originals.
        self.assertTrue(log.is_file())
        self.assertTrue(Path(other["manifest_path"]).is_file())
        self.assertEqual(len(self.store.pending()), 1)

    def test_existing_destination_blocks_without_overwriting_and_can_retry(self):
        record, directory, _ = self.staged()
        destination = self.target.directory / record["run_id"]
        destination.mkdir(parents=True)
        sentinel = destination / "keep.txt"
        sentinel.write_text("history")
        with self.assertRaises((OSError, ValueError)):
            self.store.decide(record["run_id"], "save")
        self.assertEqual(sentinel.read_text(), "history")
        self.assertTrue(Path(record["manifest_path"]).exists())
        self.assertTrue(self.store.pending()[0]["error"])
        shutil.rmtree(destination)
        self.assertEqual(self.store.decide(record["run_id"], "save")["state"], "saved")

    def test_tampering_and_symlink_are_rejected_but_discard_is_possible(self):
        record, _, _ = self.staged()
        trajectory = Path(record["map_path"])
        trajectory.write_text("altered")
        with self.assertRaisesRegex(ValueError, "内容发生变化"):
            self.store.decide(record["run_id"], "save")
        trajectory.unlink()
        outside = self.workspace / "outside"
        outside.write_text("keep")
        trajectory.symlink_to(outside)
        with self.assertRaises(ValueError):
            self.store.decide(record["run_id"], "save")
        self.store.decide(record["run_id"], "discard")
        self.assertEqual(outside.read_text(), "keep")

    def test_target_replacement_is_refused_and_staged_outputs_survive(self):
        record, _, _ = self.staged()
        state_path = self.workspace / "data/logs/console/s5_test/result-decision.json"
        state = json.loads(state_path.read_text())
        state["target"]["identity"] = [0, 0]
        state_path.write_text(json.dumps(state))
        with self.assertRaisesRegex(ValueError, "变化"):
            self.store.decide(record["run_id"], "save")
        self.assertTrue(Path(record["manifest_path"]).is_file())

    def test_space_failure_does_not_lose_pending_files(self):
        record, _, _ = self.staged()
        with patch("app.assets.OutputTarget.verify", side_effect=ValueError("空间不足")):
            with self.assertRaisesRegex(ValueError, "空间不足"):
                self.store.decide(record["run_id"], "save")
        self.assertTrue(Path(record["manifest_path"]).is_file())
        self.assertFalse((self.target.directory / record["run_id"]).exists())
        self.assertEqual(self.store.decide(record["run_id"], "save")["state"], "saved")

    def test_two_clients_cannot_save_and_discard_the_same_result(self):
        record, _, _ = self.staged()
        outcomes = []
        gate = threading.Barrier(2)
        def act(action):
            gate.wait()
            try:
                outcomes.append(self.store.decide(record["run_id"], action)["state"])
            except ValueError:
                outcomes.append("conflict")
        threads = [threading.Thread(target=act, args=(action,)) for action in ("save", "discard")]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(5)
            self.assertFalse(thread.is_alive())
        self.assertEqual(outcomes.count("conflict"), 1)

    def test_crash_after_validated_staging_can_be_recovered(self):
        record, directory, _ = self.staged()
        index = directory / "result-decision.json"
        state = json.loads(index.read_text())
        state["state"] = "preparing"
        for key in ("record", "files", "artifacts", "payload_name"):
            del state[key]
        index.write_text(json.dumps(state))
        self.assertEqual(PendingResults(self.workspace).pending()[0]["run_id"], record["run_id"])

    def test_crash_after_publication_retries_only_its_own_exact_result(self):
        record, directory, _ = self.staged()
        import app.results as module
        original = module.write_json
        def fail_index(path, value):
            if path.name == "archive.json":
                raise OSError("index write interrupted")
            return original(path, value)
        with patch("app.results.write_json", side_effect=fail_index):
            with self.assertRaises(OSError):
                self.store.decide(record["run_id"], "save")
        self.assertTrue(Path(record["manifest_path"]).is_file())
        with self.assertRaisesRegex(ValueError, "已发布"):
            self.store.decide(record["run_id"], "discard")
        self.assertEqual(self.store.decide(record["run_id"], "save")["state"], "saved")

    def test_diagnostics_only_is_not_promoted_to_a_valid_trajectory(self):
        record, _, _ = self.staged(has_trajectory=False)
        self.assertEqual(self.store.pending()[0]["result_status"], "diagnostics_only")
        saved = self.store.decide(record["run_id"], "save")
        self.assertEqual(saved["record"]["status"], "diagnostics_only")
        self.assertIsNone(saved["record"]["map_path"])

    def test_path_traversal_and_symlinked_run_directory_are_refused(self):
        for invalid in ("../outside", "/tmp/x", "a/b", ".."):
            with self.assertRaises(ValueError):
                self.store.decide(invalid, "discard")
        (self.workspace / "data/logs/console").mkdir(parents=True)
        outside = self.workspace / "outside"
        outside.mkdir()
        (self.workspace / "data/logs/console/linked").symlink_to(outside)
        with self.assertRaises(ValueError):
            self.store.decide("linked", "discard")

    def test_s2_s5_s6_s7_producers_create_pending_not_selectable_maps(self):
        for scenario in ("s2", "s5", "s6", "s7"):
            with self.subTest(scenario=scenario):
                run_id = scenario + "_output"
                directory = self.workspace / "data/logs/console" / run_id
                directory.mkdir(parents=True)
                session = Session(SimpleNamespace(workspace=self.workspace), self.profile)
                session.results, session.defer_save = self.store, True
                session.active_scenario, session.run_id, session.log_directory = scenario, run_id, directory
                stage = session._result_target(self.target)
                cleanup = []
                if scenario == "s2":
                    pb, pgm, config = [directory / name for name in ("map.pbstream", "map.pgm", "map.yaml")]
                    pb.write_bytes(b"mock-pbstream")
                    pgm.write_bytes(b"P5\n2 2\n255\n" + bytes(4))
                    config.write_text("image: map.pgm\nresolution: 0.05\norigin: [0,0,0]\n")
                    record = publish_s2_archive(pb, pgm, config, stage, run_id, None, {})
                    cleanup = [pb, pgm, config]
                elif scenario == "s7":
                    pcd_dir = self.workspace / "src/FAST-LIVO2/Log/pcd"
                    result_dir = pcd_dir.parent / "result"
                    pcd_dir.mkdir(parents=True)
                    result_dir.mkdir()
                    prepared = preserve_livo_previous(self.workspace, run_id)
                    (pcd_dir / "all_raw_points.pcd").write_bytes(PCD_HEADER + bytes(12))
                    record, _ = archive_livo_run(self.workspace, run_id, S7Settings(), stage, prepared, {})
                else:
                    source = directory / "trajectory.txt"
                    source.write_text("1 0 0 0 0 0 0 1\n")
                    record = publish_vision_archive(scenario, run_id, None, stage, [(source, "trajectory")], {})
                    cleanup = [source]
                session._finish_result(record, cleanup)
                self.assertEqual(session.save_status, "awaiting_decision")
                self.assertIsNone(session.map_path)
                self.assertFalse((directory / "archive.json").exists())
                self.assertEqual(scan_2d_maps(self.workspace), [])
                self.assertTrue(all(not source.exists() for source in cleanup))
        self.assertEqual(len(self.store.pending()), 4)

    def test_s4_discard_never_deletes_the_existing_navigation_map(self):
        session = NavSlamSession(NavSlamRuntime(self.workspace), {})
        session.results, session.defer_save, session.active_scenario = self.store, True, "s4"
        session.run_id = "s4_test"
        session.log_directory = self.workspace / "data/logs/console/s4_test"
        session.log_directory.mkdir(parents=True)
        source_map = self.workspace / "used-map.yaml"
        source_map.write_text("existing map")
        session._publish_s4_manifest(self.target, {"yaml_path": str(source_map)})
        self.assertEqual(session.save_status, "awaiting_decision")
        self.store.decide(session.run_id, "discard")
        self.assertEqual(source_map.read_text(), "existing map")

    def test_duplicate_stop_cannot_change_an_in_progress_save_policy(self):
        session = Session(SimpleNamespace(workspace=self.workspace), self.profile)
        session.worker = object()
        session.stop(defer_save=True)
        session.stop()
        self.assertTrue(session.defer_save)

    def test_legacy_archive_index_failure_keeps_success_and_diagnostic(self):
        session = Session(SimpleNamespace(workspace=self.workspace), self.profile)
        session.log_directory = self.workspace
        record = {"map_path": "/already/published/scans.pcd", "manifest_path": "/already/published/run_manifest.json", "status": "saved"}
        with patch("app.session.write_json", side_effect=OSError("index unavailable")):
            session._finish_result(record)
        self.assertEqual(session.save_status, "saved")
        self.assertTrue(any("历史索引写入失败" in line["line"] for line in session.logs))

    def test_s3_api_stop_then_choose_and_old_stop_compatibility(self):
        (self.workspace / "src/FAST_LIO/PCD").mkdir(parents=True)
        (self.workspace / "src/FAST_LIO/Log").mkdir()
        session = Session(OfflineRuntime(self.workspace, "normal"), self.profile, mapping_stop_timeout=3)
        self.addCleanup(session.wait_until_finished, 10)
        self.addCleanup(session.stop)
        app = create_app(session=session, pin="result-test-pin", frontend=self.workspace)
        with TestClient(app) as client:
            self.assertEqual(client.get("/api/v1/results/pending").status_code, 401)
            self.assertEqual(client.post("/api/v1/results/x/discard").status_code, 401)
            client.post("/api/v1/auth/login", json={"pin": "result-test-pin"})
            for deferred in (True, False):
                self.assertEqual(client.post("/api/v1/session/start", json=session.settings.model_dump()).status_code, 202)
                deadline = time.monotonic() + 10
                while session.phase not in ("RUNNING", "ERROR") and time.monotonic() < deadline:
                    time.sleep(0.01)
                self.assertEqual(session.phase, "RUNNING", session.error)
                kwargs = {"json": {"defer_save": True}} if deferred else {}
                self.assertEqual(client.post("/api/v1/session/stop", **kwargs).status_code, 202)
                session.wait_until_finished(10)
                self.assertEqual(session.phase, "IDLE", session.error)
                if deferred:
                    self.assertEqual(session.save_status, "awaiting_decision")
                    self.assertEqual(session.archives(), [])
                    pending = client.get("/api/v1/results/pending").json()["results"]
                    self.assertEqual(len(pending), 1)
                    rejected = client.post("/api/v1/results/{}/save".format(session.run_id), headers={"Origin": "https://untrusted.example"})
                    self.assertEqual(rejected.status_code, 403)
                    self.assertEqual(len(client.get("/api/v1/results/pending").json()["results"]), 1)
                    saved = client.post("/api/v1/results/{}/save".format(session.run_id))
                    self.assertEqual(saved.status_code, 200, saved.text)
                    self.assertEqual(session.save_status, "saved")
                    self.assertTrue(Path(session.map_path).is_file())
                    self.assertEqual(client.post("/api/v1/results/{}/discard".format(session.run_id)).status_code, 409)
                else:
                    self.assertEqual(session.save_status, "saved")
                    self.assertEqual(client.get("/api/v1/results/pending").json()["results"], [])
        self.assertEqual(len(session.archives()), 2)


if __name__ == "__main__":
    unittest.main()
