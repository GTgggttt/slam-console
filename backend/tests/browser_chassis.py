"""Playwright E2E check for ChassisControl (hold + timed + mobile) and ZED 2i auto-SN UI."""
import json
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
from unittest.mock import patch

import uvicorn
from playwright.sync_api import expect, sync_playwright

from app.bag_recorder import BagRecorder
from app.config import CONSOLE, load_profile
from app.hardware import HardwareRuntime, HardwareSession, HardwareSettings
from app.main import _load_yaml_profiles, create_app
from app.session import Session
from app.vision import S5Settings, S6Settings, VisionRuntime, VisionSession
from tests.test_bag_decisions import FakeBagRuntime
from tests.test_chassis_teleop import WORKER_HARNESS, _ipc_call, _wait_ready_summary
from tests.test_s3 import OfflineRuntime


def _assert_no_overflow(page, label: str):
    dims = page.evaluate(
        "[document.documentElement.scrollWidth, document.documentElement.clientWidth, window.innerWidth]"
    )
    scroll_w, client_w, inner_w = dims
    assert scroll_w <= max(client_w, inner_w) + 1, f"{label}: horizontal overflow scrollWidth={scroll_w} > {dims}"


def verify(frontend: Path = CONSOLE / "frontend/dist"):
    with tempfile.TemporaryDirectory(prefix="browser-chassis-") as tmp, socket.socket() as listener:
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
            # Keep safety telemetry synced in background just like HardwareSession._add_log
            stop_reader = threading.Event()
            summary = _wait_ready_summary(worker, guard)

            with patch.dict(os.environ, env, clear=False):
                hw = HardwareSession(HardwareRuntime(ws), _load_yaml_profiles("s[01]_*.yaml"))
                hw_done = threading.Event()
                hw_worker = threading.Thread(target=hw_done.wait, daemon=True)
                hw_worker.start()
                hw.worker = hw_worker
                hw.phase = "RUNNING"
                hw.run_id = "s0-browser-teleop"
                hw.settings = HardwareSettings(
                    scenario="s0", modules=["scout"], confirm_drive=True, enable_motion=True
                )
                hw.ipc_dir = ws
                hw.safety = summary
                hw.safety_at = time.monotonic()
                hw.can_protocol = "v2"

                def pump_safety():
                    while not stop_reader.is_set() and worker.poll() is None:
                        line = worker.stdout.readline()
                        if line and line.startswith("{"):
                            try:
                                parsed = json.loads(line)
                            except ValueError:
                                continue
                            with hw.lock:
                                hw.safety = parsed
                                hw.safety_at = time.monotonic()

                reader = threading.Thread(target=pump_safety, daemon=True)
                reader.start()

                (ws / "data").mkdir(exist_ok=True)
                s3 = Session(OfflineRuntime(ws, "normal"), load_profile())
                bag = BagRecorder(FakeBagRuntime(ws), ("data",))
                vision = VisionSession(VisionRuntime(ws), _load_yaml_profiles("s[56]_*.yaml"))
                app = create_app(session=s3, hardware=hw, vision=vision, bag=bag,
                                 pin="chassis-ui-pin", frontend=frontend)

                listener.bind(("127.0.0.1", 0))
                port = listener.getsockname()[1]
                base_url = f"http://127.0.0.1:{port}"
                server = uvicorn.Server(uvicorn.Config(app, log_level="warning"))
                thread = threading.Thread(target=server.run, kwargs={"sockets": [listener]}, daemon=True)
                thread.start()
                try:
                    deadline = time.monotonic() + 5
                    while not server.started and time.monotonic() < deadline:
                        time.sleep(0.02)
                    assert server.started

                    with sync_playwright() as pw:
                        browser = pw.chromium.launch(executable_path="/usr/bin/google-chrome")
                        page = browser.new_page(viewport={"width": 1280, "height": 900})
                        errors = []
                        page.on("pageerror", lambda err: errors.append(str(err)))

                        page.goto(base_url)
                        page.get_by_label("控制台 PIN").fill("chassis-ui-pin")
                        page.get_by_role("button", name="登录").click()
                        expect(page.get_by_role("heading", name="S0 硬件点检")).to_be_visible()
                        expect(page.get_by_text("实时连接")).to_be_visible()

                        # 0. Verify S0 ZED 2i intrinsic calibration panel & adjustable chessboard corner inputs
                        calib_panel = page.get_by_label("ZED 2i 相机内参标定")
                        expect(calib_panel.get_by_role("heading", name="ZED 2i 相机内参标定（双目棋盘格）")).to_be_visible()
                        cols_input = calib_panel.get_by_label("内角点列数 (cols)")
                        rows_input = calib_panel.get_by_label("内角点行数 (rows)")
                        sq_input = calib_panel.get_by_label("单格边长 (mm)")
                        expect(cols_input).to_have_value("11")
                        expect(rows_input).to_have_value("8")
                        calib_panel.get_by_role("button", name="9×6 · 25mm").click()
                        expect(cols_input).to_have_value("9")
                        expect(rows_input).to_have_value("6")
                        expect(sq_input).to_have_value("25")
                        cols_input.fill("10")
                        expect(cols_input).to_have_value("10")
                        page.set_viewport_size({"width": 360, "height": 800})
                        _assert_no_overflow(page, "mobile-360-s0-calib")
                        page.set_viewport_size({"width": 1280, "height": 900})

                        # 1. Open topbar 底盘遥控 drawer
                        page.get_by_role("button", name="底盘遥控 · 已解锁").click()
                        drawer = page.locator(".drawer-panel")
                        expect(drawer.get_by_role("heading", name="底盘移动控制（速度与方向）")).to_be_visible()
                        expect(drawer.get_by_text("遥控已解锁")).to_be_visible()

                        # 2. Set speed preset "标准" (0.20 m/s, 0.45 rad/s) and hold 前进 button
                        # Simulate a transient CAN 0x211 blip (lease revoked + brief ready=False) mid-hold;
                        # verify the held button automatically re-acquires and keeps driving WITHOUT releasing!
                        drawer.get_by_role("button", name="标准").click()
                        fwd = drawer.get_by_role("button", name="前进")
                        fwd.dispatch_event("pointerdown")
                        time.sleep(0.24)
                        # Inject transient lease drop (estop + immediate reset mimics CAN 0x211 blip revoking lease)
                        with hw.lock:
                            hw.safety = dict(hw.safety, ready=False, lease_active=False, linear_cmd=0.0)
                            hw.safety_at = time.monotonic()
                        _ipc_call(guard, {"action": "estop"})
                        _ipc_call(guard, {"action": "reset"})
                        samples_at_blip = len(output.read_text(encoding="utf-8").splitlines())
                        time.sleep(0.32)
                        fwd.dispatch_event("pointerup")
                        time.sleep(0.15)
                        post_blip_samples = [
                            json.loads(line)
                            for line in output.read_text(encoding="utf-8").splitlines()[samples_at_blip:]
                            if line
                        ]
                        assert [0.2, 0.0] in post_blip_samples, (
                            f"Expected automatic hold recovery [0.2, 0.0] after transient blip, got {set(map(tuple, post_blip_samples))}"
                        )

                        # 3. Timed move mode: 0.5s 原地左转
                        drawer.get_by_role("tab", name="定速定向定时移动").click()
                        drawer.get_by_label("前进 / 转向方向").select_option("turn_left")
                        drawer.get_by_role("button", name="0.5s").click()
                        drawer.get_by_role("button", name="按设定方向移动").click()
                        time.sleep(0.85)
                        expect(drawer.get_by_role("button", name="按设定方向移动")).to_be_enabled()

                        # 4. Mobile viewports 390x844 and 360x800 with drawer open -> zero horizontal overflow
                        page.set_viewport_size({"width": 390, "height": 844})
                        _assert_no_overflow(page, "mobile-390-chassis-drawer")
                        page.set_viewport_size({"width": 360, "height": 800})
                        _assert_no_overflow(page, "mobile-360-chassis-drawer")
                        drawer.get_by_role("button", name="收起面板").click()

                        # 4b. Verify Rosbag recording requires explicit user Save/Discard confirmation
                        page.set_viewport_size({"width": 1280, "height": 900})
                        page.get_by_role("button", name="Rosbag 录制").click()
                        page.get_by_role("button", name="开始录制 Rosbag").click()
                        expect(page.get_by_role("button", name="停止并选择保存")).to_be_enabled()
                        time.sleep(0.15)
                        page.get_by_role("button", name="停止并选择保存").click()
                        expect(page.get_by_role("heading", name="待保存结果（1）")).to_be_visible(timeout=6000)
                        page.get_by_role("button", name="保存结果", exact=True).click()
                        expect(page.get_by_text("最近一次 Rosbag 已确认保存")).to_be_visible(timeout=5000)
                        page.get_by_role("button", name="收起", exact=True).click()

                        # 5. Verify S5 live view, resolution/FPS + SN30889677.conf calib, embedded chassis, and S6 ZED auto-SN
                        page.set_viewport_size({"width": 1280, "height": 900})
                        page.get_by_role("button", name="S5 ORB-SLAM3").click()
                        expect(page.get_by_role("heading", name="ORB-SLAM3 实时运行效果")).to_be_visible()
                        expect(page.get_by_label("ORB-SLAM3 实时轨迹图")).to_be_visible()
                        expect(page.get_by_role("heading", name="S5 模式、相机标定与轨迹保存")).to_be_visible()
                        expect(page.get_by_role("heading", name="底盘移动控制（速度与方向）")).to_be_visible()
                        sn5_input = page.get_by_placeholder("留空 = 自动检测（共用标定）")
                        expect(sn5_input).to_have_value("")

                        res_select = page.get_by_label("相机分辨率（ZED 2i）")
                        fps_select = page.get_by_label("采集帧率 FPS")
                        res_select.select_option("VGA")
                        fps_select.select_option("100")
                        expect(page.get_by_text("LEFT_CAM_VGA", exact=False)).to_be_visible()
                        expect(page.get_by_text("fx=477.795", exact=False)).to_be_visible()
                        res_select.select_option("HD2K")
                        expect(fps_select).to_have_value("15")
                        expect(page.get_by_text("LEFT_CAM_2K", exact=False)).to_be_visible()
                        expect(page.get_by_text("fx=1911.18", exact=False)).to_be_visible()

                        # Verify S5 ORB feature count (nFeatures) input & quick presets
                        orb_feat_input = page.get_by_label("ORB 特征点数量 (nFeatures)")
                        expect(orb_feat_input).to_have_value("2800")
                        page.get_by_role("button", name="3500", exact=True).click()
                        expect(orb_feat_input).to_have_value("3500")

                        # 5b. Feed live S5 tracking preview JPEG, pose/trajectory, and Scout safety -> verify live rendering
                        import cv2
                        import numpy as np
                        s5_dir = ws / "data/logs/console/s5_browser_live"
                        s5_dir.mkdir(parents=True, exist_ok=True)
                        sample_img = np.zeros((180, 320, 3), dtype=np.uint8)
                        sample_img[:, :, 1] = 160
                        ok_enc, jpg_buf = cv2.imencode(".jpg", sample_img)
                        assert ok_enc
                        preview_file = s5_dir / "tracking_preview.jpg"
                        preview_file.write_bytes(jpg_buf.tobytes())
                        with vision.lock:
                            vision.active_scenario = "s5"
                            vision.phase = "RUNNING"
                            vision.run_id = "s5_browser_live"
                            vision.log_directory = s5_dir
                            vision.preview_path = preview_file
                            vision.s5_settings = S5Settings(
                                camera_resolution="HD720", camera_fps=30,
                                use_scout=True, confirm_drive=True, enable_motion=True,
                            )
                            vision.safety = dict(hw.safety)
                            vision.safety_at = time.monotonic()
                            vision.can_protocol = "v2"
                            vision.report = {
                                "topics": {},
                                "tf": True,
                                "pose": {"x": 1.25, "y": -0.4, "z": 0.1, "roll_deg": 0.0, "pitch_deg": 0.0, "yaw_deg": 18.5},
                                "trajectory": {
                                    "points": [[0.0, 0.0, 0.0], [0.6, -0.2, 0.05], [1.25, -0.4, 0.1]],
                                    "distance_m": 2.4,
                                    "count": 30,
                                },
                                "preview_seq": 3,
                            }
                            vision.report_at = time.monotonic()

                        preview_img = page.get_by_alt_text("ORB-SLAM3 实时跟踪画面")
                        expect(preview_img).to_be_visible(timeout=5000)
                        deadline_img = time.monotonic() + 5
                        while time.monotonic() < deadline_img:
                            if preview_img.evaluate("el => el.complete && el.naturalWidth > 0"):
                                break
                            time.sleep(0.05)
                        assert preview_img.evaluate("el => el.complete && el.naturalWidth > 0")
                        expect(page.get_by_text("+1.250 m", exact=True)).to_be_visible()
                        expect(page.get_by_text("+18.5°", exact=True)).to_be_visible()
                        expect(page.get_by_text("2.40 m", exact=True)).to_be_visible()
                        expect(page.get_by_text("遥控已解锁", exact=True)).to_be_visible()
                        page.get_by_role("button", name="轨迹 X-Z").click()

                        # 5c. Verify independent live display toggles for tracking image & trajectory
                        page.get_by_role("button", name="跟踪画面：开").click()
                        expect(page.get_by_role("button", name="跟踪画面：关")).to_be_visible()
                        expect(page.get_by_alt_text("ORB-SLAM3 实时跟踪画面")).to_have_count(0)
                        expect(page.get_by_label("ORB-SLAM3 实时轨迹图")).to_be_visible()

                        page.get_by_role("button", name="实时轨迹：开").click()
                        expect(page.get_by_role("button", name="实时轨迹：关")).to_be_visible()
                        expect(page.get_by_label("ORB-SLAM3 实时轨迹图")).to_have_count(0)
                        expect(page.get_by_text("网页实时显示已关闭", exact=True)).to_be_visible()

                        page.get_by_role("button", name="跟踪画面：关").click()
                        page.get_by_role("button", name="实时轨迹：关").click()
                        expect(page.get_by_alt_text("ORB-SLAM3 实时跟踪画面")).to_be_visible()
                        expect(page.get_by_label("ORB-SLAM3 实时轨迹图")).to_be_visible()

                        page.set_viewport_size({"width": 390, "height": 844})
                        _assert_no_overflow(page, "mobile-390-s5-live-chassis")
                        page.set_viewport_size({"width": 360, "height": 800})
                        _assert_no_overflow(page, "mobile-360-s5-live-chassis")
                        page.set_viewport_size({"width": 1280, "height": 900})

                        with vision.lock:
                            vision.phase = "IDLE"
                            vision.report_at = 0.0

                        page.get_by_role("button", name="S6 VINS-Fusion").click()
                        expect(page.get_by_role("heading", name="VINS-Fusion 实时运行效果")).to_be_visible()
                        expect(page.get_by_label("VINS-Fusion 实时轨迹图")).to_be_visible()
                        expect(page.get_by_role("heading", name="S6 双目 / 双目惯性模式、自检与回环")).to_be_visible()
                        sn6_input = page.get_by_label("相机序列号 serial_number（0 = 自动检测）")
                        expect(sn6_input).to_have_value("0")

                        # Verify S6 pure stereo mode selector & live VINS preview/trajectory
                        s6_mode_select = page.get_by_label("运行模式")
                        s6_mode_select.select_option("stereo")
                        expect(page.get_by_text("Stereo 纯双目模式不使用 IMU", exact=False)).to_be_visible()

                        s6_dir = ws / "data/logs/console/s6_browser_live"
                        s6_dir.mkdir(parents=True, exist_ok=True)
                        s6_preview = s6_dir / "vins_preview.jpg"
                        s6_preview.write_bytes(jpg_buf.tobytes())
                        with vision.lock:
                            vision.active_scenario = "s6"
                            vision.phase = "RUNNING"
                            vision.run_id = "s6_browser_live"
                            vision.log_directory = s6_dir
                            vision.preview_path = s6_preview
                            vision.s6_settings = S6Settings(mode="stereo")
                            vision.report = {
                                "topics": {},
                                "tf": False,
                                "pose": {"x": 2.1, "y": 0.35, "z": -0.05, "roll_deg": 0.0, "pitch_deg": 0.0, "yaw_deg": 9.5},
                                "trajectory": {
                                    "points": [[0.0, 0.0, 0.0], [1.0, 0.2, 0.0], [2.1, 0.35, -0.05]],
                                    "distance_m": 2.14,
                                    "count": 25,
                                },
                                "preview_seq": 5,
                            }
                            vision.report_at = time.monotonic()

                        s6_img = page.get_by_alt_text("VINS-Fusion 实时跟踪画面")
                        expect(s6_img).to_be_visible(timeout=5000)
                        deadline_s6 = time.monotonic() + 5
                        while time.monotonic() < deadline_s6:
                            if s6_img.evaluate("el => el.complete && el.naturalWidth > 0"):
                                break
                            time.sleep(0.05)
                        assert s6_img.evaluate("el => el.complete && el.naturalWidth > 0")
                        expect(page.get_by_text("+2.100 m", exact=True)).to_be_visible()
                        expect(page.get_by_text("Stereo 纯双目", exact=True)).to_be_visible()
                        page.set_viewport_size({"width": 390, "height": 844})
                        _assert_no_overflow(page, "mobile-390-s6-live")
                        page.set_viewport_size({"width": 360, "height": 800})
                        _assert_no_overflow(page, "mobile-360-s6-live")
                        with vision.lock:
                            vision.phase = "IDLE"
                            vision.report_at = 0.0

                        assert not errors, errors
                        browser.close()
                finally:
                    hw_done.set()
                    hw.worker = None
                    server.should_exit = True
                    thread.join(10)
                    stop_reader.set()
                    worker.kill()
                    worker.wait(timeout=3)

        samples = [json.loads(line) for line in output.read_text(encoding="utf-8").splitlines() if line]
        assert [0.2, 0.0] in samples, f"Expected forward [0.2, 0.0] in samples, got unique={set(map(tuple, samples))}"
        assert [0.0, 0.45] in samples, f"Expected turn_left [0.0, 0.45] in samples, got unique={set(map(tuple, samples))}"
        assert samples[-1] == [0.0, 0.0], f"Expected final velocity [0.0, 0.0], got {samples[-1]}"


if __name__ == "__main__":
    target = Path(sys.argv[1]) if len(sys.argv) > 1 else CONSOLE / "frontend/dist"
    verify(target)
    print("浏览器底盘遥控（按住点动 + 定时移动 + 移动端适配）与 ZED 自动 SN 校验通过")
