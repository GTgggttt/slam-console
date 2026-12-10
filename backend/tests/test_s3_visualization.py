"""Offline tests for S3 live odometry tracking, PointCloud2 downsampling, and visualization endpoint."""
import json
import struct
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

from fastapi.testclient import TestClient

from app.config import load_profile
from app.main import create_app
from app.ros_probe import CloudPreviewBuffer, OdometryTracker, _parse_cli, extract_xyz_points
from app.session import Session
from tests.test_s3 import OfflineRuntime


class S3VisualizationTests(unittest.TestCase):
    def test_odometry_tracker_pose_speed_and_trajectory(self):
        tracker = OdometryTracker(min_step_m=0.05, max_points=10)
        q_id = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
        # 90 deg yaw quaternion: z=sin(pi/4), w=cos(pi/4)
        q_yaw90 = SimpleNamespace(x=0.0, y=0.0, z=0.70710678, w=0.70710678)
        tracker.update(SimpleNamespace(x=0.0, y=0.0, z=0.0), q_id, now=10.0)
        tracker.update(SimpleNamespace(x=0.5, y=0.0, z=0.1), q_yaw90, now=10.5)
        odom, traj = tracker.snapshot()
        self.assertIsNotNone(odom)
        self.assertAlmostEqual(odom["x"], 0.5, places=3)
        self.assertAlmostEqual(odom["z"], 0.1, places=3)
        self.assertAlmostEqual(odom["yaw_deg"], 90.0, places=1)
        self.assertGreater(odom["speed"], 0.2)
        self.assertGreater(odom["distance_m"], 0.5)
        self.assertEqual(odom["count"], 2)
        self.assertEqual(len(traj["points"]), 2)

    def test_pointcloud2_extraction_and_voxel_buffer(self):
        # Pack 40 points (x, y, z, intensity) at 16 bytes each + 1 NaN point + 1 out-of-range point
        raw = bytearray()
        for idx in range(40):
            raw.extend(struct.pack("<ffff", idx * 0.4, (idx % 5) * 0.3, 0.2 * (idx % 3), 1.0))
        raw.extend(struct.pack("<ffff", float("nan"), 1.0, 2.0, 0.0))
        raw.extend(struct.pack("<ffff", 500.0, 1.0, 2.0, 0.0))
        fields = [
            SimpleNamespace(name="x", offset=0, datatype=7),
            SimpleNamespace(name="y", offset=4, datatype=7),
            SimpleNamespace(name="z", offset=8, datatype=7),
            SimpleNamespace(name="intensity", offset=12, datatype=7),
        ]
        msg = SimpleNamespace(point_step=16, is_bigendian=False, fields=fields, data=bytes(raw))
        pts = extract_xyz_points(msg, max_points=100, max_range=120.0)
        self.assertEqual(len(pts), 40)

        buf = CloudPreviewBuffer(voxel_size=0.25, max_map_points=30, max_scan_points=20)
        buf.ingest(pts)
        payload = buf.to_payload(seq=3)
        self.assertEqual(payload["seq"], 3)
        self.assertLessEqual(payload["map_count"], 30)
        self.assertLessEqual(len(payload["scan_points"]), 20)
        self.assertEqual(payload["scan_count"], 1)

        self.assertEqual(_parse_cli(["--cloud-out", "/tmp/c.json"]), "/tmp/c.json")
        self.assertIsNone(_parse_cli([]))

    def test_visualization_endpoint_auth_and_safe_path(self):
        with tempfile.TemporaryDirectory(prefix="s3-vis-api-") as tmp:
            ws = Path(tmp)
            (ws / "data").mkdir()
            s3 = Session(OfflineRuntime(ws, "normal"), load_profile())
            app = create_app(session=s3, pin="s3-vis-pin")
            headers = {"Host": "127.0.0.1", "Origin": "http://127.0.0.1"}
            client = TestClient(app, base_url="http://127.0.0.1")

            self.assertEqual(client.get("/api/v1/session/visualization", headers=headers).status_code, 401)
            login = client.post("/api/v1/auth/login", json={"pin": "s3-vis-pin"}, headers=headers)
            self.assertEqual(login.status_code, 200)

            # Empty when no run visualization exists yet
            self.assertEqual(client.get("/api/v1/session/visualization", headers=headers).status_code, 204)

            # Valid preview JSON inside run log_directory returns 200
            run_dir = ws / "data/logs/console/s3_vis_run"
            run_dir.mkdir(parents=True)
            vis_file = run_dir / "s3_cloud_preview.json"
            sample_payload = {
                "seq": 5,
                "map_points": [[0.0, 0.0, 0.0], [1.2, 0.5, 0.3]],
                "scan_points": [[1.2, 0.5, 0.3]],
                "map_count": 2,
                "scan_count": 5,
            }
            vis_file.write_text(json.dumps(sample_payload), encoding="utf-8")
            with s3.lock:
                s3.log_directory = run_dir
                s3.cloud_preview_path = vis_file
                s3.report = {
                    "topics": {},
                    "tf": True,
                    "odometry": {
                        "x": 1.2, "y": 0.5, "z": 0.3,
                        "roll_deg": 0.1, "pitch_deg": -0.2, "yaw_deg": 42.0,
                        "vx": 0.3, "vy": 0.0, "vz": 0.0, "speed": 0.3,
                        "distance_m": 2.1, "count": 25,
                    },
                    "trajectory": {"points": [[0.0, 0.0, 0.0], [1.2, 0.5, 0.3]], "distance_m": 2.1, "count": 25},
                    "cloud_seq": 5,
                    "cloud_points": 2,
                }
                s3.report_at = time.monotonic()

            snap = client.get("/api/v1/session", headers=headers).json()
            self.assertTrue(snap["has_visualization"])
            self.assertEqual(snap["cloud_seq"], 5)
            self.assertEqual(snap["odometry"]["yaw_deg"], 42.0)

            resp = client.get("/api/v1/session/visualization", headers=headers)
            self.assertEqual(resp.status_code, 200)
            self.assertEqual(resp.json()["map_count"], 2)

            # Symlink escape must be rejected (204)
            outside = ws / "secret.json"
            outside.write_text('{"secret":true}', encoding="utf-8")
            vis_file.unlink()
            vis_file.symlink_to(outside)
            self.assertEqual(client.get("/api/v1/session/visualization", headers=headers).status_code, 204)


if __name__ == "__main__":
    unittest.main()
