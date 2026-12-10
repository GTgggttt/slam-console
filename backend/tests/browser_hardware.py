"""Browser smoke against test-only subprocesses and a fake CAN receiver."""
import shutil
import socket
import sys
import tempfile
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import uvicorn
from playwright.sync_api import expect, sync_playwright

from app.config import CONSOLE, load_profile
from app.hardware import HardwareSession
from app.main import create_app
from app.session import Session
from tests.test_hardware import FakeRuntime
from tests.test_s3 import OfflineRuntime


def verify(frontend):
    with tempfile.TemporaryDirectory() as temp, socket.socket() as listener:
        root = Path(temp)
        (root / 'launch').mkdir()
        name = 'scout_mini_hi12h3_ekf.launch'
        shutil.copyfile(CONSOLE.parent / 'launch' / name, root / 'launch' / name)
        runtime = FakeRuntime(root)
        runtime.open_feedback = lambda: SimpleNamespace(sample=lambda: 'v2', close=lambda: None)
        hardware = HardwareSession(runtime, {key: {'startup_timeout': 3} for key in ('s0', 's1')})
        s3 = Session(OfflineRuntime(root, 'normal'), load_profile())
        app = create_app(session=s3, pin='hardware-browser-pin', frontend=frontend, hardware=hardware)
        listener.bind(('127.0.0.1', 0))
        server = uvicorn.Server(uvicorn.Config(app, log_level='warning'))
        thread = threading.Thread(target=server.run, kwargs={'sockets': [listener]}, daemon=True)
        thread.start()
        try:
            deadline = time.monotonic() + 5
            while not server.started and time.monotonic() < deadline:
                time.sleep(.02)
            assert server.started
            with sync_playwright() as manager:
                browser = manager.chromium.launch(executable_path='/usr/bin/google-chrome')
                page = browser.new_page(viewport={'width': 1100, 'height': 850})
                errors = []
                page.on('pageerror', lambda error: errors.append(str(error)))
                page.goto(f'http://127.0.0.1:{listener.getsockname()[1]}')
                page.get_by_label('控制台 PIN').fill('hardware-browser-pin')
                page.get_by_role('button', name='登录').click()
                page.get_by_role('button', name='S0 硬件点检').click()
                page.get_by_role('button', name='运行预检').click()
                expect(page.get_by_text('隔离预检', exact=True).first).to_be_visible()
                page.get_by_role('button', name='启动点检').click()
                expect(page.get_by_role('cell', name='V2', exact=True)).to_be_visible()
                assert not runtime.calls
                page.get_by_role('button', name='停止 S0/S1 会话').click()
                expect(page.get_by_text('待命', exact=True)).to_be_visible()
                page.get_by_role('button', name='S1 底盘定位').click()
                expect(page.get_by_role('button', name='启动静态 EKF')).to_be_disabled()
                page.get_by_text('确认启动真实 Scout 驱动', exact=True).click()
                page.get_by_role('button', name='启动静态 EKF').click()
                expect(page.get_by_text('运行中', exact=True)).to_be_visible()
                expect(page.get_by_text('/odometry/filtered', exact=True)).to_be_visible()
                expect(page.get_by_text('归属已确认', exact=True)).to_be_visible()
                page.set_viewport_size({'width': 360, 'height': 800})
                assert page.evaluate('document.documentElement.scrollWidth') <= 360
                page.get_by_role('button', name='停止 S0/S1 会话').click()
                expect(page.get_by_text('待命', exact=True)).to_be_visible()
                page.get_by_role('button', name='S3 三维建图').click()
                expect(page.get_by_role('heading', name='FAST-LIO2 真机建图')).to_be_visible()
                assert not errors, errors
                browser.close()
        finally:
            server.should_exit = True
            thread.join(10)


if __name__ == '__main__':
    verify(Path(sys.argv[1]))
    print('浏览器 S0/S1 静态流程和 S3 场景切换通过')
