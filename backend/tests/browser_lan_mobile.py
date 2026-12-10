"""Playwright verification for brand rename, mobile viewports (360/390), ProjectCatalog, S7, and dual-client sync."""
import socket
import tempfile
import threading
import time
from dataclasses import replace
from pathlib import Path

import uvicorn
import yaml
from playwright.sync_api import expect, sync_playwright

from app.config import CONSOLE, load_profile
from app.fast_livo import FastLivoSession
from app.main import create_app
from app.session import Session
from app.slam_registry import ProjectRegistry
from tests.test_s3 import OfflineRuntime
from tests.test_v2_lan_and_projects import FakeLivoRuntime, _populate_mock_workspace


def _assert_no_overflow(page, label: str):
    dims = page.evaluate("[document.documentElement.scrollWidth, document.documentElement.clientWidth, window.innerWidth]")
    scroll_w, client_w, inner_w = dims
    assert scroll_w <= max(client_w, inner_w) + 1, f"{label}: horizontal overflow scrollWidth={scroll_w} > {dims}"


def verify():
    with tempfile.TemporaryDirectory() as tmp, socket.socket() as listener:
        ws = Path(tmp)
        _populate_mock_workspace(ws)
        s3 = Session(OfflineRuntime(ws, "normal"), replace(load_profile(), startup_timeout=4, minimum_free_bytes=0))
        s7_profile = yaml.safe_load((CONSOLE / "scenarios/s7_fastlivo2_lio.yaml").read_text(encoding="utf-8"))
        s7_profile["startup_timeout"] = 4
        s7_profile["minimum_free_bytes"] = 0
        livo = FastLivoSession(FakeLivoRuntime(ws, "normal"), s7_profile, mapping_stop_timeout=5)
        fake_devices = {
            "lidar_eno1": {"id": "lidar_eno1", "label": "Helios (eno1)", "ok": True, "detail": "192.168.1.102"},
            "imu_serial": {"id": "imu_serial", "label": "HI12H3 (/dev/ttyUSB0)", "ok": True, "detail": "ready"},
            "zed_usb": {"id": "zed_usb", "label": "ZED 2i (USB 2b03)", "ok": False, "detail": "未插入"},
            "scout_can0": {"id": "scout_can0", "label": "Scout CAN (can0)", "ok": False, "detail": "未连接"},
            "display": {"id": "display", "label": "DISPLAY", "ok": False, "detail": "headless"},
        }
        registry = ProjectRegistry(ws, CONSOLE / "scenarios/extensions", device_prober=lambda: fake_devices)
        app = create_app(session=s3, livo=livo, registry=registry, pin="mobile-lan-pin")

        listener.bind(("127.0.0.1", 0))
        port = listener.getsockname()[1]
        base_url = f"http://127.0.0.1:{port}"
        server = uvicorn.Server(uvicorn.Config(app, log_level="warning"))
        thread = threading.Thread(target=server.run, kwargs={"sockets": [listener]}, daemon=True)
        thread.start()
        try:
            deadline = time.monotonic() + 5
            while not server.started and time.monotonic() < deadline:
                time.sleep(0.025)
            assert server.started, "模拟服务未启动"

            with sync_playwright() as pw:
                browser = pw.chromium.launch(executable_path="/usr/bin/google-chrome")
                desktop_ctx = browser.new_context(viewport={"width": 1280, "height": 900})
                mobile_ctx = browser.new_context(
                    viewport={"width": 390, "height": 844},
                    is_mobile=True,
                    has_touch=True,
                )
                desktop = desktop_ctx.new_page()
                mobile = mobile_ctx.new_page()
                errors = []
                desktop.on("pageerror", lambda err: errors.append(f"desktop: {err}"))
                mobile.on("pageerror", lambda err: errors.append(f"mobile: {err}"))

                # 1. Verify brand rename on login & manifest
                mobile.goto(base_url)
                assert mobile.title() == "SLAM 真机控制台", mobile.title()
                expect(mobile.get_by_role("heading", name="SLAM 真机控制台")).to_be_visible()
                body_text = mobile.inner_text("body")
                assert "Catkin-WS" not in body_text and "catkin_wa" not in body_text
                manifest = mobile.evaluate("fetch('/manifest.webmanifest').then(r => r.json())")
                assert manifest["name"] == "SLAM 真机控制台"
                _assert_no_overflow(mobile, "mobile-login-390")

                # Login on both mobile and desktop (both land on S0 by default)
                mobile.get_by_label("控制台 PIN").fill("mobile-lan-pin")
                mobile.get_by_role("button", name="登录").click()
                expect(mobile.get_by_role("heading", name="S0 硬件点检")).to_be_visible()
                expect(mobile.get_by_text("实时连接")).to_be_visible()

                desktop.goto(base_url)
                desktop.get_by_label("控制台 PIN").fill("mobile-lan-pin")
                desktop.get_by_role("button", name="登录").click()
                expect(desktop.get_by_role("heading", name="S0 硬件点检")).to_be_visible()
                expect(desktop.get_by_text("实时连接")).to_be_visible()
                desktop.get_by_role("button", name="S3 三维建图").click()
                expect(desktop.get_by_role("heading", name="FAST-LIO2 真机建图")).to_be_visible()

                # 2. Check ProjectCatalog & BagRecorder & all tabs at 390x844 and 360x800
                mobile.get_by_role("button", name="项目清单").click()
                expect(mobile.get_by_text("已接通 SLAM 建图与定位项目（5 项）")).to_be_visible()
                expect(mobile.get_by_text("FAST-LIVO2 纯 LIO 三维建图")).to_be_visible()
                expect(mobile.get_by_text("FAST-LIVO2 视觉融合模式 (LIVO · 实验待标定)")).to_be_visible()
                _assert_no_overflow(mobile, "mobile-catalog-390")
                mobile.get_by_role("button", name="收起清单").click()

                mobile.get_by_role("button", name="Rosbag 录制").click()
                expect(mobile.get_by_text("通用 Rosbag 录制器（S0–S7）")).to_be_visible()
                _assert_no_overflow(mobile, "mobile-bag-390")
                mobile.get_by_role("button", name="收起").click()

                mobile.set_viewport_size({"width": 360, "height": 800})
                for tab_name in (
                    "S3 三维建图", "S7 FAST-LIVO2", "S2 二维建图", "S5 ORB-SLAM3",
                    "S6 VINS-Fusion", "S4 自主导航", "S1 底盘定位", "S0 硬件点检",
                ):
                    mobile.get_by_role("button", name=tab_name).click()
                    _assert_no_overflow(mobile, f"mobile-360-{tab_name}")

                # 3. Dual-client cooperative S7 start on mobile -> mutex & switch & stop on desktop
                mobile.set_viewport_size({"width": 390, "height": 844})
                mobile.get_by_role("button", name="S7 FAST-LIVO2").click()
                expect(mobile.get_by_role("heading", name="FAST-LIVO2 纯 LIO 建图")).to_be_visible()
                mobile.get_by_role("button", name="折叠状态").click()
                mobile.get_by_role("button", name="展开状态").click()
                mobile.get_by_role("button", name="运行预检").click()
                expect(mobile.get_by_text("FAST-LIVO2 模拟预检通过")).to_be_visible()
                mobile.get_by_label("实验名").fill("手机协同建图")
                mobile.get_by_role("button", name="启动纯 LIO 建图").click()
                expect(mobile.get_by_text("建图中", exact=True)).to_be_visible()
                expect(mobile.get_by_text("连通", exact=True)).to_be_visible()

                # Desktop on S3 sees running banner & gets mutex rejection on competing start
                expect(desktop.get_by_role("button", name="切换到运行项目")).to_be_visible(timeout=5000)
                desktop.get_by_role("button", name="启动建图").click()
                expect(desktop.get_by_text("已有 S7 会话")).to_be_visible()

                # Desktop switches to active S7 and stops/archives it
                desktop.get_by_role("button", name="切换到运行项目").click()
                expect(desktop.get_by_role("heading", name="FAST-LIVO2 纯 LIO 建图")).to_be_visible()
                desktop.get_by_role("button", name="结束运行并选择保存").click()
                expect(desktop.get_by_role("heading", name="待保存结果（1）")).to_be_visible()
                expect(mobile.get_by_role("heading", name="待保存结果（1）")).to_be_visible()
                assert not livo.manifest_path
                _assert_no_overflow(mobile, "mobile-pending-390")
                # Either authenticated device may make the shared decision.
                mobile.get_by_role("button", name="保存结果", exact=True).click()
                expect(desktop.get_by_text("FAST-LIVO2 点云与清单已归档")).to_be_visible()
                expect(mobile.get_by_text("FAST-LIVO2 点云与清单已归档")).to_be_visible()

                # Global E-Stop banner + mobile logout invalidation
                mobile.get_by_role("button", name="全局急停 (Space)").click()
                expect(mobile.get_by_text("网页软件急停不替代车体物理急停拍钮")).to_be_visible()
                mobile.get_by_role("button", name="退出").click()
                expect(mobile.get_by_label("控制台 PIN")).to_be_visible()

                assert not errors, errors
                browser.close()
        finally:
            server.should_exit = True
            thread.join(10)


if __name__ == "__main__":
    verify()
    print("浏览器手机窄屏 (360/390)、品牌更名、多项目清单、S7 与双端协同通过")
