"""Isolated tests for Rosbag user save/discard confirmation via PendingResults."""
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

from fastapi.testclient import TestClient

from app.bag_recorder import BagRecorder, BagRuntime
from app.config import load_profile
from app.main import create_app
from app.session import Session
from tests.test_s3 import OfflineRuntime


class FakeBagRuntime(BagRuntime):
    def __init__(self, workspace: Path, *, corrupt: bool = False, drop_space_after: int = 0):
        super().__init__(workspace)
        self.corrupt = corrupt
        self.drop_space_after = drop_space_after
        self.free_calls = 0

    def master_online(self) -> bool:
        return True

    def free_bytes(self, directory: Path) -> int:
        self.free_calls += 1
        if self.drop_space_after and self.free_calls > self.drop_space_after:
            return 512 * 1024 ** 2
        return 4 * 1024 ** 3

    def spawn_bag(self, bag_path: Path, topics, log_file: Path):
        if self.corrupt:
            code = (
                "import signal, time\n"
                "from pathlib import Path\n"
                f"Path({str(bag_path) + '.active'!r}).write_bytes(b'PARTIAL')\n"
                "signal.signal(signal.SIGINT, lambda *_: exit(0))\n"
                "time.sleep(30)\n"
            )
        else:
            code = (
                "import signal, time\n"
                "from pathlib import Path\n"
                f"bag = Path({str(bag_path)!r})\n"
                "bag.write_bytes(b'ROSBAG_ACTIVE')\n"
                "def seal(*_):\n"
                "    bag.write_bytes(b'#ROSBAG V2.0\\nSEALED_DATA')\n"
                "    raise SystemExit(0)\n"
                "signal.signal(signal.SIGINT, seal)\n"
                "time.sleep(30)\n"
            )
        stream = log_file.open("a", encoding="utf-8")
        try:
            return subprocess.Popen(
                [sys.executable, "-c", code],
                stdout=stream, stderr=subprocess.STDOUT, start_new_session=True,
            )
        finally:
            stream.close()

    def inspect_bag(self, bag_path: Path):
        if not bag_path.is_file() or bag_path.stat().st_size == 0:
            return None
        return {"duration": 1.5, "messages": 88, "size": bag_path.stat().st_size}


class BagDecisionTests(unittest.TestCase):
    def _make_client(self, ws: Path, runtime: FakeBagRuntime):
        (ws / "data").mkdir(exist_ok=True)
        bag = BagRecorder(runtime, ("data",))
        s3 = Session(OfflineRuntime(ws, "normal"), load_profile())
        app = create_app(session=s3, bag=bag, pin="bag-decision-pin")
        client = TestClient(app, base_url="http://127.0.0.1:8088")
        login = client.post("/api/v1/auth/login", json={"pin": "bag-decision-pin"})
        self.assertEqual(login.status_code, 200)
        cookies = {"s3_console_session": login.cookies["s3_console_session"]}
        return client, cookies, bag

    def test_bag_save_and_discard_require_explicit_user_decision(self):
        with tempfile.TemporaryDirectory(prefix="bag-decisions-") as tmp:
            ws = Path(tmp)
            client, cookies, bag = self._make_client(ws, FakeBagRuntime(ws))

            # 1. Start recording -> nothing written to data/bags yet
            started = client.post(
                "/api/v1/bag/start",
                json={"scenario": "s3", "topics": ["/rslidar_points", "/imu/data"], "bag_name": "keep_me"},
                cookies=cookies,
            )
            self.assertEqual(started.status_code, 202, started.text)
            run1 = started.json()["run_id"]
            self.assertTrue(run1.startswith("bag_keep_me_"))
            self.assertIsNone(started.json()["bag_path"])
            self.assertFalse((ws / "data/bags" / run1).exists())

            # Cannot save/discard while still recording
            self.assertEqual(client.get("/api/v1/results/pending", cookies=cookies).json()["results"], [])
            self.assertEqual(client.post(f"/api/v1/results/{run1}/save", cookies=cookies).status_code, 409)

            # Stop recording -> enters awaiting_decision, still NOT in data/bags!
            time.sleep(0.15)
            self.assertEqual(client.post("/api/v1/bag/stop", cookies=cookies).status_code, 202)
            bag.wait_until_finished(5)

            status1 = client.get("/api/v1/bag/status", cookies=cookies).json()
            self.assertEqual(status1["phase"], "IDLE")
            self.assertEqual(status1["save_status"], "awaiting_decision")
            self.assertIsNone(status1["bag_path"])
            self.assertEqual(status1["recent"], [])
            self.assertFalse((ws / "data/bags" / run1).exists())

            pending = client.get("/api/v1/results/pending", cookies=cookies).json()["results"]
            self.assertEqual(len(pending), 1)
            self.assertEqual(pending[0]["run_id"], run1)
            self.assertEqual(pending[0]["scenario"], "bag-s3")
            self.assertTrue(any(f["name"].endswith(".bag") for f in pending[0]["files"]))

            # User approves Save -> atomically published to data/bags/<run1>/
            saved = client.post(f"/api/v1/results/{run1}/save", cookies=cookies)
            self.assertEqual(saved.status_code, 200, saved.text)
            saved_record = saved.json()["record"]
            saved_bag = Path(saved_record["bag_path"])
            self.assertTrue(saved_bag.is_file())
            self.assertEqual(saved_bag.parent, (ws / "data/bags" / run1).resolve())
            self.assertTrue(saved_bag.read_bytes().endswith(b"SEALED_DATA"))
            self.assertFalse((ws / "data/logs/console" / run1 / "pending-results" / run1).exists())

            status1_after = client.get("/api/v1/bag/status", cookies=cookies).json()
            self.assertEqual(status1_after["save_status"], "saved")
            self.assertEqual(status1_after["bag_path"], str(saved_bag))
            self.assertEqual(len(status1_after["recent"]), 1)
            self.assertEqual(client.get("/api/v1/results/pending", cookies=cookies).json()["results"], [])

            # 2. Second recording -> User chooses Discard -> nothing in data/bags, staging cleaned, log kept
            started2 = client.post(
                "/api/v1/bag/start",
                json={"scenario": "s1", "topics": ["/odom", "/imu/data"], "bag_name": "drop_me"},
                cookies=cookies,
            )
            self.assertEqual(started2.status_code, 202, started2.text)
            run2 = started2.json()["run_id"]
            time.sleep(0.15)
            client.post("/api/v1/bag/stop", cookies=cookies)
            bag.wait_until_finished(5)

            pending2 = client.get("/api/v1/results/pending", cookies=cookies).json()["results"]
            self.assertEqual([p["run_id"] for p in pending2], [run2])

            discarded = client.post(f"/api/v1/results/{run2}/discard", cookies=cookies)
            self.assertEqual(discarded.status_code, 200, discarded.text)
            self.assertFalse((ws / "data/bags" / run2).exists())
            self.assertFalse((ws / "data/logs/console" / run2 / "pending-results" / run2).exists())
            self.assertTrue((ws / "data/logs/console" / run2 / "rosbag.log").is_file())

            status2_after = client.get("/api/v1/bag/status", cookies=cookies).json()
            self.assertEqual(status2_after["save_status"], "discarded")
            self.assertIsNone(status2_after["bag_path"])
            # Recent list still only contains the saved bag
            self.assertEqual([r["bag_id"] for r in status2_after["recent"]], [run1])

    def test_low_space_auto_sealed_bag_stages_and_can_still_be_saved_or_discarded(self):
        with tempfile.TemporaryDirectory(prefix="bag-lowspace-") as tmp:
            ws = Path(tmp)
            client, cookies, bag = self._make_client(ws, FakeBagRuntime(ws, drop_space_after=2))
            started = client.post(
                "/api/v1/bag/start",
                json={"scenario": "s7", "topics": ["/rslidar_points"], "bag_name": "low_space"},
                cookies=cookies,
            )
            self.assertEqual(started.status_code, 202)
            run_id = started.json()["run_id"]
            bag.wait_until_finished(6)

            status = client.get("/api/v1/bag/status", cookies=cookies).json()
            self.assertEqual(status["phase"], "IDLE")
            self.assertEqual(status["save_status"], "awaiting_decision")
            self.assertTrue(status["low_space_warning"])
            # Even with low disk space, user can still confirm save without hitting 2 GiB start gate
            saved = client.post(f"/api/v1/results/{run_id}/save", cookies=cookies)
            self.assertEqual(saved.status_code, 200, saved.text)
            self.assertTrue(Path(saved.json()["record"]["bag_path"]).is_file())

    def test_corrupt_bag_recording_never_pollutes_pending_results(self):
        with tempfile.TemporaryDirectory(prefix="bag-corrupt-") as tmp:
            ws = Path(tmp)
            client, cookies, bag = self._make_client(ws, FakeBagRuntime(ws, corrupt=True))
            started = client.post(
                "/api/v1/bag/start",
                json={"scenario": "s0", "topics": ["/odom"]},
                cookies=cookies,
            )
            self.assertEqual(started.status_code, 202)
            time.sleep(0.15)
            client.post("/api/v1/bag/stop", cookies=cookies)
            bag.wait_until_finished(5)

            status = client.get("/api/v1/bag/status", cookies=cookies).json()
            self.assertEqual(status["phase"], "ERROR")
            self.assertEqual(status["save_status"], "failed")
            self.assertEqual(client.get("/api/v1/results/pending", cookies=cookies).json()["results"], [])


if __name__ == "__main__":
    unittest.main()
