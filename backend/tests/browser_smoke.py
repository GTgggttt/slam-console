"""Run the built page against a temporary simulator, without ROS or devices."""

import socket
import json
import tempfile
import threading
import time
from pathlib import Path
from dataclasses import replace

import uvicorn
from playwright.sync_api import expect, sync_playwright

from app.assets import binary_pcd_points
from app.config import load_profile
from app.main import create_app
from app.session import Session
from tests.test_s3 import OfflineRuntime


def verify():
    with tempfile.TemporaryDirectory() as path, socket.socket() as listener:
        workspace = Path(path)
        (workspace / "src/FAST_LIO/PCD").mkdir(parents=True)
        (workspace / "src/FAST_LIO/Log").mkdir()
        session = Session(OfflineRuntime(workspace, "normal"),
                          replace(load_profile(), startup_timeout=4, minimum_free_bytes=0))
        app = create_app(session=session, pin="browser-test-pin")
        listener.bind(("127.0.0.1", 0))
        server = uvicorn.Server(uvicorn.Config(app, log_level="warning"))
        thread = threading.Thread(target=server.run, kwargs={"sockets": [listener]}, daemon=True)
        thread.start()
        try:
            deadline = time.monotonic() + 5
            while not server.started and time.monotonic() < deadline:
                time.sleep(0.025)
            if not server.started:
                raise RuntimeError("模拟 HTTP 服务未就绪")
            with sync_playwright() as playwright:
                browser = playwright.chromium.launch(executable_path="/usr/bin/google-chrome")
                page = browser.new_page(viewport={"width": 1200, "height": 900})
                errors = []
                page.on("pageerror", lambda error: errors.append(str(error)))
                page.goto("http://127.0.0.1:{}".format(listener.getsockname()[1]))
                page.get_by_label("控制台 PIN").fill("browser-test-pin")
                page.get_by_role("button", name="登录").click()
                expect(page.get_by_role("heading", name="S0 硬件点检")).to_be_visible()
                expect(page.get_by_text("实时连接")).to_be_visible()
                page.get_by_role("button", name="S3 三维建图").click()
                expect(page.get_by_role("heading", name="FAST-LIO2 真机建图")).to_be_visible()
                page.get_by_label("预设").select_option("indoor")
                expect(page.get_by_label("地图体素 (m)")).to_have_value("0.15")
                page.get_by_label("保存目录").fill("data/my_maps")
                page.get_by_label("实验名").fill("网页验收")
                page.get_by_role("button", name="运行预检").click()
                expect(page.get_by_text("模拟预检通过", exact=True)).to_be_visible()
                page.get_by_role("button", name="启动建图").click()
                expect(page.get_by_text("建图中", exact=True)).to_be_visible()
                expect(page.get_by_text("连通", exact=True)).to_be_visible()
                # Verify S3 live visualization window, 3D/XZ view switches, odometry HUD, and adjustable hardware panel
                expect(page.get_by_role("heading", name="FAST-LIO2 实时运行可视化与里程计")).to_be_visible()
                expect(page.get_by_label("S3 FAST-LIO2 实时点云与轨迹画布")).to_be_visible()
                expect(page.get_by_role("separator", name="拖动调节左右面板宽度")).to_be_visible()
                vis_file = session.log_directory / "s3_cloud_preview.json"
                vis_file.write_text(json.dumps({
                    "seq": 4,
                    "map_points": [[0.0, 0.0, 0.0], [1.5, 0.8, 0.3], [3.0, -0.4, 0.6]],
                    "scan_points": [[3.0, -0.4, 0.6]],
                    "map_count": 3,
                    "scan_count": 4,
                }), encoding="utf-8")
                with session.lock:
                    session.report["odometry"] = {
                        "x": 3.0, "y": -0.4, "z": 0.6,
                        "roll_deg": 0.5, "pitch_deg": -1.2, "yaw_deg": 32.5,
                        "vx": 0.45, "vy": 0.0, "vz": 0.0, "speed": 0.45,
                        "distance_m": 4.2, "count": 40,
                    }
                    session.report["trajectory"] = {
                        "points": [[0.0, 0.0, 0.0], [1.5, 0.8, 0.3], [3.0, -0.4, 0.6]],
                        "distance_m": 4.2,
                        "count": 40,
                    }
                    session.report["cloud_seq"] = 4
                    session.report["cloud_points"] = 3
                    session.report_at = time.monotonic()
                page.get_by_role("button", name="侧视 X-Z").click()
                page.get_by_role("button", name="3D 透视").click()
                expect(page.get_by_role("button", name="重置视角")).to_be_visible()
                page.get_by_role("button", name="俯视 X-Y").click()
                page.get_by_role("button", name="折叠配置").click()
                expect(page.get_by_role("button", name="展开配置")).to_be_visible()
                expect(page.get_by_text("运行中参数", exact=True).first).to_be_visible()
                page.get_by_role("button", name="展开配置").click()
                page.get_by_role("button", name="打开本机 RViz").click()
                expect(page.get_by_role("button", name="关闭本机 RViz")).to_be_visible()
                page.get_by_label("点云样式").select_option("Points")
                page.get_by_label("点大小 (px)").fill("7")
                page.get_by_role("button", name="应用到 RViz").click()
                expect(page.get_by_text("已刷新本机 RViz", exact=True)).to_be_visible()
                page.get_by_role("button", name="结束运行并选择保存").click()
                expect(page.get_by_role("heading", name="待保存结果（1）")).to_be_visible()
                assert session.save_status == "awaiting_decision"
                assert session.archives() == []
                page.set_viewport_size({"width": 360, "height": 800})
                assert page.evaluate("document.documentElement.scrollWidth") <= 360
                page.get_by_role("button", name="稍后处理").click()
                expect(page.get_by_role("button", name="展开处理")).to_be_visible()
                page.reload()
                expect(page.get_by_role("heading", name="S0 硬件点检")).to_be_visible()
                page.get_by_role("button", name="S3 三维建图").click()
                expect(page.get_by_role("button", name="保存结果", exact=True)).to_be_visible()
                page.get_by_role("button", name="保存结果", exact=True).click()
                expect(page.get_by_text("地图已保存", exact=True)).to_be_visible()
                expect(page.get_by_text("网页验收", exact=True).first).to_be_visible()
                state = session.snapshot()
                archive = Path(state["map_path"])
                assert archive.parent.parent == workspace / "data/my_maps"
                assert binary_pcd_points(archive) == 1
                manifest = json.loads(Path(state["manifest_path"]).read_text())
                assert manifest["effective_ros_params"]["filter_size_map"] == 0.15
                assert manifest["rviz_revisions"][-1]["settings"]["point_size_px"] == 7
                # A separate round can be discarded only after explicit confirmation.
                page.get_by_role("button", name="启动建图").click()
                expect(page.get_by_text("建图中", exact=True)).to_be_visible()
                page.get_by_role("button", name="结束运行并选择保存").click()
                expect(page.get_by_role("button", name="丢弃本轮结果")).to_be_visible()
                run_dir = session.log_directory
                pending_copy = run_dir / "pending-results"
                page.get_by_role("button", name="丢弃本轮结果").click()
                expect(page.get_by_role("button", name="确认丢弃")).to_be_visible()
                page.get_by_role("button", name="取消", exact=True).click()
                expect(page.get_by_role("button", name="丢弃本轮结果")).to_be_visible()
                page.get_by_role("button", name="丢弃本轮结果").click()
                page.get_by_role("button", name="确认丢弃").click()
                expect(page.get_by_text("已丢弃", exact=False)).to_be_visible()
                assert not list(pending_copy.glob("*/scans.pcd"))
                assert archive.is_file()
                assert session.save_status == "discarded"
                assert (run_dir / "mapping.log").is_file()
                page.set_viewport_size({"width": 360, "height": 800})
                assert page.evaluate("document.documentElement.scrollWidth") <= 360
                assert not errors, errors
                browser.close()
        finally:
            server.should_exit = True
            thread.join(10)


if __name__ == "__main__":
    verify()
    print("浏览器 S3 保存/稍后/刷新/取消及丢弃闭环通过，历史 PCD 与日志保留")
