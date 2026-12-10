"""Offline unit & API tests for S0 ZED 2i stereo intrinsic calibration."""
import json
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

from fastapi.testclient import TestClient
from pydantic import ValidationError

from app.camera_calib import (
    BOARD_PRESETS,
    CalibStartSettings,
    CalibrationRuntime,
    CalibrationSession,
    parse_stereo_calib_yaml,
)
from app.config import CONSOLE, load_profile
from app.main import _load_yaml_profiles, create_app
from app.session import Session
from app.vision import VisionRuntime, VisionSession
from tests.test_s3 import OfflineRuntime


FAKE_CAPTURE_SCRIPT = r"""
import json, os, sys, time
from pathlib import Path

img_dir = Path(sys.argv[1])
preview_path = Path(sys.argv[2])
cols = int(sys.argv[3])
rows = int(sys.argv[4])
(img_dir / "left").mkdir(parents=True, exist_ok=True)
(img_dir / "right").mkdir(parents=True, exist_ok=True)

preview_path.write_bytes(b"\xff\xd8\xff\xe0FAKECALIBJPG\xff\xd9")
saved = 0
auto_interval = 0.0
seq = 1

def emit_status():
    global seq
    seq += 1
    print(json.dumps({
        "type": "status",
        "sn": 30889677,
        "width": 1280,
        "height": 720,
        "fps": 30,
        "cols": cols,
        "rows": rows,
        "found_left": True,
        "found_right": True,
        "saved": saved,
        "preview_seq": seq,
        "auto_interval": auto_interval,
    }), flush=True)

emit_status()
for raw in sys.stdin:
    cmd = raw.strip()
    if cmd == "capture":
        saved += 1
        (img_dir / "left" / f"{saved:04d}.png").write_bytes(b"PNG")
        (img_dir / "right" / f"{saved:04d}.png").write_bytes(b"PNG")
        print(json.dumps({"type": "event", "event": "captured", "saved": saved, "message": f"Saved pair #{saved}"}), flush=True)
        emit_status()
    elif cmd == "delete_last":
        if saved > 0:
            (img_dir / "left" / f"{saved:04d}.png").unlink(missing_ok=True)
            (img_dir / "right" / f"{saved:04d}.png").unlink(missing_ok=True)
            saved -= 1
            print(json.dumps({"type": "event", "event": "deleted", "saved": saved, "message": "Deleted last"}), flush=True)
            emit_status()
    elif cmd.startswith("auto "):
        auto_interval = float(cmd.split()[1])
        print(json.dumps({"type": "event", "event": "auto_updated", "saved": saved, "message": "Auto updated"}), flush=True)
        emit_status()
    elif cmd == "quit":
        print(json.dumps({"type": "event", "event": "stopped", "saved": saved, "message": "Stopped"}), flush=True)
        break
"""


class FakeCalibrationRuntime(CalibrationRuntime):
    def __init__(self, workspace: Path, sample_calib_yaml: Path, serials=None):
        super().__init__(workspace)
        self.sample_calib_yaml = sample_calib_yaml
        self._serials = [30889677] if serials is None else list(serials)
        self.capture_calls = []
        self.calibrate_calls = []

    def detect_serials(self):
        return list(self._serials)

    def check_ready(self, settings: CalibStartSettings):
        if not self._serials:
            raise RuntimeError("未检测到已连接的 ZED 2i 相机（USB VID 2b03）")

    def spawn_capture(self, settings: CalibStartSettings, images_dir: Path, preview_path: Path):
        self.capture_calls.append(settings.model_dump())
        return subprocess.Popen(
            [
                sys.executable, "-c", FAKE_CAPTURE_SCRIPT,
                str(images_dir), str(preview_path),
                str(settings.board_cols), str(settings.board_rows),
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            encoding="utf-8",
            errors="replace",
            start_new_session=True,
        )

    def run_calibrate(self, settings: CalibStartSettings, images_dir: Path,
                      out_calib: Path, out_slam: Path) -> subprocess.CompletedProcess:
        self.calibrate_calls.append({
            "cols": settings.board_cols,
            "rows": settings.board_rows,
            "square_mm": settings.square_mm,
            "images_dir": str(images_dir),
        })
        out_calib.write_bytes(self.sample_calib_yaml.read_bytes())
        out_slam.write_text("%YAML:1.0\nCamera.fx: 956.0\n", encoding="utf-8")
        return subprocess.CompletedProcess(args=["calibrate"], returncode=0, stdout="Stereo RMS: 0.158 px\n")


class CameraCalibTests(unittest.TestCase):
    def test_settings_validation_and_presets(self):
        self.assertGreaterEqual(len(BOARD_PRESETS), 4)
        s = CalibStartSettings(
            board_cols=9, board_rows=6, square_mm=25.0,
            camera_resolution="VGA", camera_fps=60, auto_interval=1.5, calib_name="lab_board_9x6",
        )
        self.assertEqual((s.board_cols, s.board_rows, s.square_mm), (9, 6, 25.0))

        # Invalid corner counts, square size, incompatible FPS, bad auto interval, bad name
        for kwargs in (
            {"board_cols": 3},
            {"board_rows": 2},
            {"square_mm": 1.0},
            {"camera_resolution": "HD2K", "camera_fps": 30},
            {"auto_interval": 0.2},
            {"calib_name": "../escape"},
            {"unknown_field": 1},
        ):
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(ValidationError):
                    CalibStartSettings(**kwargs)

    def test_parse_real_stereo_calib_yaml(self):
        sample = CONSOLE.parent / "src/orb_slam3_ros/calibrate/stereo_calib.yaml"
        if not sample.is_file():
            self.skipTest("Sample stereo_calib.yaml not present")
        parsed = parse_stereo_calib_yaml(sample, sample.with_name("orb_slam3_ready.yaml"))
        self.assertEqual((parsed["image_width"], parsed["image_height"]), (1280, 720))
        self.assertEqual((parsed["board_cols"], parsed["board_rows"]), (11, 8))
        self.assertAlmostEqual(parsed["square_mm"], 15.0, places=2)
        self.assertEqual(parsed["quality"], "good")
        self.assertAlmostEqual(parsed["baseline_mm"], 119.74, places=1)
        self.assertGreater(parsed["left"]["fx"], 900.0)
        self.assertGreater(parsed["rectified"]["bf"], 100.0)

    def test_api_workflow_preview_mutex_and_archive(self):
        sample = CONSOLE.parent / "src/orb_slam3_ros/calibrate/stereo_calib.yaml"
        self.assertTrue(sample.is_file(), "Expected real stereo_calib.yaml for fixture")
        with tempfile.TemporaryDirectory(prefix="zed-calib-api-") as tmp:
            ws = Path(tmp)
            (ws / "data").mkdir()
            rt = FakeCalibrationRuntime(ws, sample)
            calib = CalibrationSession(rt)
            s3 = Session(OfflineRuntime(ws, "normal"), load_profile())
            vision = VisionSession(VisionRuntime(ws), _load_yaml_profiles("s[56]_*.yaml"))
            app = create_app(session=s3, vision=vision, calib=calib, pin="calib-test-pin")
            headers = {"Host": "127.0.0.1:8443", "Origin": "http://127.0.0.1:8443"}
            client = TestClient(app, base_url="http://127.0.0.1:8443")

            # Unauthenticated access rejected
            self.assertEqual(client.get("/api/v1/calibration/info", headers=headers).status_code, 401)
            self.assertEqual(client.get("/api/v1/calibration/preview", headers=headers).status_code, 401)

            login = client.post("/api/v1/auth/login", json={"pin": "calib-test-pin"}, headers=headers)
            self.assertEqual(login.status_code, 200)

            info = client.get("/api/v1/calibration/info", headers=headers).json()
            self.assertEqual(info["detected_serial_numbers"], [30889677])
            self.assertEqual(info["recent"], [])

            # Start capture with custom chessboard 9x6 @ 25mm
            started = client.post(
                "/api/v1/calibration/start",
                json={
                    "board_cols": 9,
                    "board_rows": 6,
                    "square_mm": 25.0,
                    "camera_resolution": "HD720",
                    "camera_fps": 30,
                    "calib_name": "board_9x6",
                },
                headers=headers,
            )
            self.assertEqual(started.status_code, 202, started.text)

            # Wait for preview and status
            deadline = time.monotonic() + 5.0
            snap = {}
            while time.monotonic() < deadline:
                snap = client.get("/api/v1/calibration/session", headers=headers).json()
                if snap["has_preview"] and snap["detected_serial_number"] == 30889677:
                    break
                time.sleep(0.05)
            self.assertTrue(snap["has_preview"])
            self.assertTrue(snap["found_left"])
            self.assertTrue(snap["found_right"])

            # Preview serves JPEG
            pv = client.get("/api/v1/calibration/preview", headers=headers)
            self.assertEqual(pv.status_code, 200)
            self.assertEqual(pv.headers["content-type"], "image/jpeg")
            self.assertTrue(pv.content.startswith(b"\xff\xd8"))

            # Mutex blocks S5 while calibration holds the ZED 2i camera
            pf = client.post("/api/v1/vision/s5/preflight", json={}, headers=headers).json()
            self.assertFalse(pf["ok"])
            self.assertIn("S0 相机标定", pf["detail"])
            ov = client.get("/api/v1/overview", headers=headers).json()
            self.assertEqual(ov["active"]["scenario"], "s0")

            # Capture 7 frames, delete 1 -> 6 pairs
            for _ in range(7):
                r = client.post("/api/v1/calibration/action", json={"action": "capture"}, headers=headers)
                self.assertEqual(r.status_code, 200, r.text)
            r_del = client.post("/api/v1/calibration/action", json={"action": "delete_last"}, headers=headers)
            self.assertEqual(r_del.status_code, 200)
            r_auto = client.post(
                "/api/v1/calibration/action",
                json={"action": "set_auto", "auto_interval": 2.0},
                headers=headers,
            )
            self.assertEqual(r_auto.status_code, 200)

            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                snap = client.get("/api/v1/calibration/session", headers=headers).json()
                if snap["saved_pairs"] == 6 and snap["auto_interval"] == 2.0:
                    break
                time.sleep(0.05)
            self.assertEqual(snap["saved_pairs"], 6)
            self.assertEqual(snap["auto_interval"], 2.0)

            # Trigger calibration computation
            comp = client.post("/api/v1/calibration/compute", headers=headers)
            self.assertEqual(comp.status_code, 202, comp.text)

            deadline = time.monotonic() + 8.0
            while time.monotonic() < deadline:
                snap = client.get("/api/v1/calibration/session", headers=headers).json()
                if snap["phase"] == "DONE":
                    break
                time.sleep(0.05)
            self.assertEqual(snap["phase"], "DONE", snap)
            self.assertIsNotNone(snap["result"])
            self.assertEqual(snap["result"]["quality"], "good")
            self.assertEqual(rt.calibrate_calls[0]["cols"], 9)
            self.assertEqual(rt.calibrate_calls[0]["rows"], 6)
            self.assertAlmostEqual(rt.calibrate_calls[0]["square_mm"], 25.0)

            # Recent archive list now contains the completed calibration
            info_after = client.get("/api/v1/calibration/info", headers=headers).json()
            self.assertEqual(len(info_after["recent"]), 1)
            self.assertEqual(info_after["recent"][0]["calib_name"], "board_9x6")


if __name__ == "__main__":
    unittest.main()
