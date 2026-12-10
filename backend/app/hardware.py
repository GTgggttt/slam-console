"""S0/S1 configuration, preflight and supervised session."""
import fcntl
import json
import xmlrpc.client
import os
import socket
import stat
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace
from typing import List, Literal, Optional
from uuid import uuid4

import yaml
from pydantic import BaseModel, ConfigDict, Field, model_validator

from .can_feedback import CanFeedback, check_interface, runtime_checksum_validation
from .config import CONSOLE
from .lidar_network import check_lidar_route
from .runtime import Runtime, TimedTransport
from .session import Cancelled, Session


class HardwareSettings(BaseModel):
    model_config = ConfigDict(extra='forbid')
    scenario: Literal['s0', 's1'] = 's0'
    modules: List[Literal['can', 'imu', 'lidar', 'zed', 'scout']] = Field(default_factory=list)
    imu_port: str = Field(default='/dev/ttyUSB0', pattern=r'^/dev/tty(?:USB|ACM)[0-9]+$')
    imu_baudrate: Literal[115200, 230400, 460800, 921600] = 115200
    imu_frame: str = Field(default='imu_link', pattern=r'^[a-zA-Z][a-zA-Z0-9_]*$', max_length=48)
    frequency: float = Field(default=30, ge=10, le=50, allow_inf_nan=False)
    imu_x: float = Field(default=0, ge=-2, le=2, allow_inf_nan=False)
    imu_y: float = Field(default=0, ge=-2, le=2, allow_inf_nan=False)
    imu_z: float = Field(default=0, ge=-2, le=2, allow_inf_nan=False)
    imu_roll: float = Field(default=0, ge=-3.142, le=3.142, allow_inf_nan=False)
    imu_pitch: float = Field(default=0, ge=-3.142, le=3.142, allow_inf_nan=False)
    imu_yaw: float = Field(default=0, ge=-3.142, le=3.142, allow_inf_nan=False)
    confirm_drive: bool = False
    enable_motion: bool = False
    max_linear: float = Field(default=0.35, ge=0.05, le=0.50, allow_inf_nan=False)
    max_angular: float = Field(default=0.80, ge=0.10, le=1.00, allow_inf_nan=False)

    @model_validator(mode='after')
    def compatible(self):
        if self.scenario == 's1' and self.modules:
            raise ValueError('S1 使用固定模块组合')
        if len(self.modules) != len(set(self.modules)) or {'can', 'scout'} <= set(self.modules):
            raise ValueError('模块重复或 CAN 与 Scout 重叠')
        if self.imu_frame in {'base_link', 'odom', 'map'}:
            raise ValueError('IMU frame 与已有坐标系冲突')
        return self

    @property
    def active_modules(self):
        return ('scout', 'imu', 'ekf') if self.scenario == 's1' else tuple(self.modules or ['can'])


class ControlRequest(BaseModel):
    model_config = ConfigDict(extra='forbid')
    action: Literal['estop', 'reset']
    run_id: str


class TeleopRequest(BaseModel):
    model_config = ConfigDict(extra='forbid', allow_inf_nan=False)
    action: Literal['acquire', 'drive', 'release']
    run_id: str = Field(min_length=1, max_length=128)
    lease: Optional[str] = Field(default=None, max_length=64)
    challenge: Optional[str] = Field(default=None, max_length=64)
    deadman: bool = False
    linear: float = Field(default=0.0, ge=-0.50, le=0.50)
    angular: float = Field(default=0.0, ge=-1.00, le=1.00)


BASE_NODES = {'/rosout', '/console_hardware_probe', '/console_drive'}
SCOUT_NODE = '/scout_base_node'
EKF_NODE = '/scout_ekf'
# 0x211 arrives every 200 ms against a 250 ms freshness window, so one lost frame or one
# scheduling hiccup already reports unhealthy. Only a sustained loss may tear a session down.
SAFETY_DEBOUNCE = 0.5


def write_configs(workspace, directory, settings, velocity_topic):
    if 'scout' in settings.active_modules:
        root = ET.Element('launch')
        group = ET.SubElement(root, 'group')
        ET.SubElement(group, 'remap', {'from': '/cmd_vel', 'to': velocity_topic})
        include = ET.SubElement(group, 'include', {
            'file': '$(find scout_bringup)/launch/scout_mini_robot_base.launch'})
        for name, value in {'port_name': 'can0', 'simulated_robot': 'false',
                            'pub_tf': str(settings.scenario == 's0').lower()}.items():
            ET.SubElement(include, 'arg', {'name': name, 'value': value})
        ET.ElementTree(root).write(directory / 'scout.launch')
    if settings.scenario == 's1':
        tree = ET.parse(workspace / 'launch/scout_mini_hi12h3_ekf.launch')
        for include in tree.findall('include'):
            tree.getroot().remove(include)
        params = tree.find("node[@name='scout_ekf']/rosparam")
        effective = yaml.safe_load(params.text)
        effective['frequency'] = settings.frequency
        params.text = '\n' + yaml.safe_dump(effective)
        for arg in tree.findall('arg'):
            name = arg.get('name')
            if name == 'imu_frame' or name in {'imu_x', 'imu_y', 'imu_z', 'imu_roll', 'imu_pitch', 'imu_yaw'}:
                arg.set('default', str(getattr(settings, name)))
        tree.write(directory / 'ekf.launch')


class HardwareRuntime(Runtime):
    def __init__(self, workspace):
        super().__init__(workspace, 0)
        self.drive_window = os.environ.get('CONSOLE_SCOUT_STATIC_WINDOW') == '1'
        self.motion_window = self.drive_window and os.environ.get('CONSOLE_SCOUT_MOTION_WINDOW') == '1'
        self.can_inspection_profile = os.environ.get('CONSOLE_CAN_INSPECTION_PROFILE', 'auto')

    def environment(self, settings):
        env = dict(os.environ, ROS_MASTER_URI=self.master_uri, PYTHONUNBUFFERED='1')
        env.pop('CONSOLE_PIN', None)
        return env

    def spawn(self, command, settings, log_directory):
        entry = Path(__file__).with_name('hardware_process.py')
        return super().spawn([sys.executable, str(entry), str(os.getpid()), *command],
                             settings, log_directory)

    def graph(self):
        with xmlrpc.client.ServerProxy(self.master_uri, transport=TimedTransport()) as master:
            code, _, state = master.getSystemState('/console_hardware')
            if code != 1:
                raise RuntimeError('无法确认 ROS Master 归属')
            code, _, simulated = master.getParam('/console_hardware', '/use_sim_time')
            if code == 1 and simulated is not False:
                raise RuntimeError('S0/S1 需要真实时钟')
        return {node for category in state for _, nodes in category for node in nodes}

    def open_feedback(self):
        check_interface()
        return CanFeedback()

    def feedback_for(self, settings):
        if (settings.scenario != 's0' or settings.active_modules != ('can',)
                or self.can_inspection_profile == 'auto'):
            return self.open_feedback()
        check_interface()
        return CanFeedback(profile=self.can_inspection_profile)

    def preflight(self, settings):
        modules = settings.active_modules
        lidar_detail = None
        try:
            if self.master_online():
                raise RuntimeError('检测到外部 ROS Master，请确认本地身份及归属后结束外部会话')
            if 'scout' in modules:
                verified, reason = runtime_checksum_validation(self.workspace)
                if not verified:
                    raise RuntimeError('S1/Scout 静态启动受阻：' + reason +
                                       '；需要完成驱动/SDK 配套构建验证，重复使能 can0 无法解决')
            if 'imu' in modules:
                if not stat.S_ISCHR(os.stat(settings.imu_port).st_mode) or not os.access(
                        settings.imu_port, os.R_OK | os.W_OK):
                    raise RuntimeError('IMU 串口不可用')
            if 'lidar' in modules:
                lidar_detail = check_lidar_route()
            if 'zed' in modules:
                if not Path('/usr/local/zed').is_dir():
                    raise RuntimeError('未安装 ZED SDK (/usr/local/zed)')
                usb_root = Path('/sys/bus/usb/devices')
                vendors = [p.read_text(encoding='utf-8', errors='ignore').strip().lower()
                           for p in usb_root.glob('*/idVendor') if p.is_file()]
                if '2b03' not in vendors:
                    raise RuntimeError('未检测到 ZED 2i USB 设备（VID 2b03），请检查 USB 3.0 连接')
            if {'can', 'scout'}.intersection(modules):
                can = self.feedback_for(settings)
                try:
                    deadline = time.monotonic() + 1.5
                    protocol = None
                    while time.monotonic() < deadline:
                        protocol = can.sample()
                        if protocol:
                            break
                        time.sleep(0.02)
                    if not protocol:
                        raise RuntimeError(can.diagnostic or '未收到同一 Scout 协议的新鲜系统及运动反馈')
                finally:
                    can.close()
        except (RuntimeError, OSError, ValueError, subprocess.SubprocessError) as error:
            return False, str(error)
        detail = '只读预检通过'
        if lidar_detail:
            detail += '，' + lidar_detail
        if {'can', 'scout'}.intersection(modules):
            detail += f'，Scout CAN {protocol}'
        if modules == ('can',) and self.can_inspection_profile != 'auto':
            detail = ('S0 CAN 只收点检通过：所选线格式 Scout Mini V2，系统/运动/遥控反馈新鲜；'
                      '未验证发送者身份，不构成驱动、S1、导航或运动授权')
        return True, detail


class HardwareSession(Session):
    def __init__(self, runtime, profiles):
        self.profiles = profiles
        super().__init__(runtime, SimpleNamespace(settings=HardwareSettings(), startup_timeout=15))
        self.safety = {}
        self.safety_at = 0.0
        self.can_protocol = None
        self.ipc_dir = None
        self.unhealthy_since = {}

    def snapshot(self):
        with self.lock:
            state = super().snapshot()
            live = time.monotonic() - self.report_at < 0.6
            safety_snap = self.safety.copy() if time.monotonic() - self.safety_at < 0.35 else {}
            state.update(topics={topic: self.report.get('topics', {}).get(topic, {}) if live else {}
                                 for topic in self.topic_names()},
                         odometry=self.report.get('odometry', {}) if live else {},
                         scenario=self.settings.scenario, can_protocol=self.can_protocol,
                         diagnostic=self.report.get('fault'),
                         safety=safety_snap,
                         motion_allowed=bool(safety_snap.get('motion_allowed')),
                         motion_window=self.runtime.motion_window,
                         log_directory=str(self.log_directory or ''))
            return state

    def topic_names(self):
        mapping = {'scout': '/odom', 'imu': '/imu/data', 'lidar': '/rslidar_points',
                   'zed': '/zed2i/zed_node/left/image_rect_color', 'ekf': '/odometry/filtered'}
        return tuple(mapping[name] for name in self.settings.active_modules if name in mapping)

    def rviz_command(self):
        modules = self.settings.active_modules
        cfg = None
        if 'ekf' in modules:
            cfg = CONSOLE / 'scenarios/rviz/s1_ekf.rviz'
        elif 'lidar' in modules:
            cfg = self.workspace / 'src/rslidar_sdk/rviz/rviz.rviz'
        elif 'scout' in modules:
            cfg = CONSOLE / 'scenarios/rviz/s0_scout.rviz'
        if cfg is not None and cfg.is_file():
            return ['rviz', '-d', str(cfg), '__name:=hardware_console_rviz']
        return ['rviz', '__name:=hardware_console_rviz']

    def toggle_rviz(self):
        with self.lock:
            if self.phase != 'RUNNING' or self.cancel.is_set() or not self.topic_names():
                raise RuntimeError('请先等待包含 ROS 模块的 S0/S1 会话运行就绪')
            previous = self.children.get('rviz')
            if previous is not None and previous.poll() is None:
                self._stop_rviz(previous)
            else:
                if not os.environ.get('DISPLAY'):
                    raise RuntimeError('车端控制台未取得 DISPLAY')
                self._start_rviz(self.rviz_command())
            return self.snapshot()

    def preflight(self, settings):
        with self.lock:
            if self.worker is not None:
                return False, '已有 S0/S1 会话'
        lock_path = self.workspace / 'data/logs/fastlio2/start.lock'
        try:
            fd = os.open(lock_path, os.O_RDONLY | os.O_NOFOLLOW)
        except FileNotFoundError:
            pass
        except OSError as error:
            return False, str(error)
        else:
            try:
                fcntl.flock(fd, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except OSError as error:
                return False, '无法取得共享资源锁：' + str(error)
            finally:
                os.close(fd)
        return self.runtime.preflight(settings)

    def start(self, settings):
        if 'scout' in settings.active_modules and (not self.runtime.drive_window or not settings.confirm_drive):
            raise RuntimeError('Scout 静态调试需要车端窗口授权和界面确认')
        if settings.enable_motion and (
                'scout' not in settings.active_modules
                or not self.runtime.motion_window
                or not settings.confirm_drive):
            raise RuntimeError('解锁底盘非零运动需要车端开启 CONSOLE_SCOUT_MOTION_WINDOW=1 及界面安全确认')
        with self.lock:
            if self.worker is not None:
                raise RuntimeError('已有 S0/S1 会话')
            self.log_directory = self.workspace / 'data/logs/console' / (
                settings.scenario + '-' + uuid4().hex)
            self.run_id = self.log_directory.name
            self.settings = settings
            self.profile.startup_timeout = self.profiles[settings.scenario]['startup_timeout']
            self.logs.clear()
            self.safety, self.report = {}, {}
            self.unhealthy_since = {}
            self.safety_at = self.report_at = 0.0
            self.can_protocol = self.error = None
            self.cancel.clear()
            self.phase, self.step = 'PREFLIGHT', 'preflight'
            self.worker = threading.Thread(target=self._run, daemon=True, name='hardware-session')
            self.worker.start()
            return self.snapshot()

    def _add_log(self, name, line):
        if name == 'safety' and line.startswith('{'):
            try:
                state = json.loads(line)
            except ValueError:
                pass
            else:
                with self.lock:
                    self.safety = state
                    self.safety_at = time.monotonic()
                    self.can_protocol = state.get('protocol')
                self.changed.set()
                return
        super()._add_log(name, line)

    def _sustained(self, key, healthy):
        """Report a loss only after it outlasts SAFETY_DEBOUNCE; each condition keeps its own timer."""
        now = time.monotonic()
        with self.lock:
            if healthy:
                self.unhealthy_since.pop(key, None)
                return False
            since = self.unhealthy_since.setdefault(key, now)
        return now - since >= SAFETY_DEBOUNCE

    def _check_children(self):
        super()._check_children()
        fault = self.report.get('fault')
        if fault:
            raise RuntimeError(fault)
        if 'scout' in self.children and self._sustained('ready', self.safety_ready()):
            raise RuntimeError('安全出口或 CAN 反馈丢失')

    def ready(self, topics, tf=False):
        state = self.snapshot()
        return all(state['topics'][name].get('ready') for name in topics) and (
            not tf or state['tf'] and time.monotonic() - self.report_at < 0.6)

    def control(self, request):
        with self.lock:
            if (request.run_id != self.run_id or self.ipc_dir is None
                    or request.action == 'reset' and self.phase != 'RUNNING'):
                raise RuntimeError('安全会话不可用')
            result = self._ipc(request.action)
            self._add_log('safety', '软件急停已锁存' if request.action == 'estop' else '软件急停已复位')
            return result

    def global_estop(self):
        with self.lock:
            if self.worker is None or self.ipc_dir is None:
                return False
            try:
                self._ipc('estop')
                self._add_log('safety', '全局急停已触发（零速锁存）')
                return True
            except RuntimeError:
                return False

    def teleop(self, request: TeleopRequest):
        with self.lock:
            if request.run_id != self.run_id or self.ipc_dir is None or self.phase != 'RUNNING':
                raise RuntimeError('底盘遥控会话不可用，请先等待 Scout 驱动运行就绪')
            if not self.safety.get('motion_allowed'):
                raise RuntimeError('当前会话未解锁非零底盘运动（保持静态零速保护）')
            if self.safety.get('estopped') and request.action != 'release':
                raise RuntimeError('当前处于急停锁存状态，请先在车端复位急停')
            params = {}
            if request.action == 'drive':
                params = {
                    'lease': request.lease,
                    'challenge': request.challenge,
                    'deadman': request.deadman,
                    'linear': request.linear,
                    'angular': request.angular,
                }
            elif request.action == 'release':
                params = {'lease': request.lease}
            reply = self._ipc(request.action, **params)
            if request.action == 'acquire':
                self._add_log('safety', '已取得底盘遥控独占租约（250 ms 看门狗保护）')
            elif request.action == 'release':
                self._add_log('safety', '已释放底盘遥控租约并归零速度')
            return {'ok': True, **reply, 'safety': self.snapshot()['safety']}

    def _ipc(self, action, **params):
        remote = str(self.ipc_dir / 'guard')
        address = '\0console-' + uuid4().hex
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
                channel.bind(address)
                channel.connect(remote)
                channel.settimeout(0.12)
                payload = {'action': action}
                payload.update(params)
                channel.send(json.dumps(payload).encode())
                reply = json.loads(channel.recv(2048))
        except (OSError, ValueError) as error:
            raise RuntimeError('安全进程无响应') from error
        if 'error' in reply:
            raise RuntimeError(reply['error'])
        return reply

    def _run(self):
        lock_fd = None
        ipc = None
        feedback = None
        error = None
        try:
            lock_path = self.workspace / 'data/logs/fastlio2/start.lock'
            lock_path.parent.mkdir(parents=True, exist_ok=True)
            lock_fd = os.open(lock_path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o664)
            try:
                fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as conflict:
                raise RuntimeError('已有会话持有共享资源锁') from conflict
            self.log_directory.mkdir(parents=True)
            mode = self.settings
            modules = mode.active_modules
            ok, detail = self.runtime.preflight(mode)
            (self.log_directory / 'preflight.log').write_text(detail + '\n')
            self._add_log('preflight', detail)
            if not ok:
                raise RuntimeError(detail)
            self._check_children()
            if 'can' in modules:
                feedback = self.runtime.feedback_for(mode)
                self._wait_for_can(feedback)
            if self.topic_names():
                if self.runtime.master_online():
                    raise RuntimeError('ROS Master 在预检后出现，停止启动')
                self._stage('master', self.runtime.master_command())
                self._wait_for(self.runtime.master_online, 'ROS Master')
                self._graph(BASE_NODES)
                owner = EKF_NODE if 'ekf' in modules else SCOUT_NODE if 'scout' in modules else '-'
                self._stage('probe', self._script('hardware_probe', owner, *self.topic_names()))
            if 'scout' in modules:
                ipc = tempfile.TemporaryDirectory(prefix='console-drive-')
                self.ipc_dir = Path(ipc.name)
                topic = '/console_drive/run_' + uuid4().hex + '/final_velocity'
                write_configs(self.workspace, self.log_directory, mode, topic)
                manual_gate = '1' if (mode.enable_motion and self.runtime.motion_window) else '0'
                self._stage('safety', self._script(
                    'drive_worker', str(self.ipc_dir / 'guard'),
                    topic, SCOUT_NODE, str(os.getpid()),
                    '', '0', str(mode.max_linear), str(mode.max_angular), manual_gate,
                ))
                self._wait_for(lambda: self.safety_ready(), '车端安全出口和 CAN 反馈')
                self._graph(BASE_NODES)
                self._stage('scout', self._launch('scout'))
                self._wait_for(lambda: self.safety_ready(True) and self.ready(('/odom',), mode.scenario == 's0'),
                               'Scout 轮速与唯一安全连接')
            if 'imu' in modules:
                self._stage('imu', ['roslaunch', '--required', 'hipnuc_imu', 'serial.launch',
                                    'port:=' + mode.imu_port, 'baudrate:=' + str(mode.imu_baudrate),
                                    'frame_id:=' + mode.imu_frame])
                self._wait_for(lambda: self.ready(('/imu/data',)), 'HI12H3')
            if 'lidar' in modules:
                self._stage('lidar', ['roslaunch', '--required', 'rslidar_sdk', 'start.launch'])
                self._wait_for(lambda: self.ready(('/rslidar_points',)), '雷达点云')
            if 'zed' in modules:
                self._stage('zed', ['roslaunch', '--required', 'zed_wrapper', 'zed2i.launch'])
                self._wait_for(lambda: self.ready(('/zed2i/zed_node/left/image_rect_color',)), 'ZED 2i 相机图像')
            if 'ekf' in modules:
                self._add_log('ekf', f'IMU 外参为现场待核值：{mode.imu_frame}, '
                              f'xyz=({mode.imu_x}, {mode.imu_y}, {mode.imu_z}), '
                              f'rpy=({mode.imu_roll}, {mode.imu_pitch}, {mode.imu_yaw})')
                self._stage('ekf', self._launch('ekf'))
                self._wait_for(lambda: self.ready(('/odometry/filtered',), True), 'EKF 与唯一 odom TF')
            with self.lock:
                self.phase, self.step = 'RUNNING', None
            allowed_nodes = BASE_NODES | {'/hardware_console_rviz'}
            for module, names in {
                'scout': {SCOUT_NODE}, 'imu': {'/hipnuc_serial'}, 'lidar': {'/rslidar_sdk_node'},
                'zed': {'/zed2i/zed_node', '/zed2i/zed2i_state_publisher'},
                'ekf': {EKF_NODE, '/scout_base_to_imu', '/scout_ekf_wheel_covariance', '/scout_ekf_imu_covariance'},
            }.items():
                if module in modules:
                    allowed_nodes.update(names)
            graph_check_at = 0.0
            while not self.cancel.wait(0.02):
                self._check_children()
                if feedback and self._sustained('can', self._receive_can(feedback)):
                    raise RuntimeError(feedback.diagnostic or 'CAN 系统或运动反馈过期')
                if 'scout' in modules and self._sustained('connected', self.safety_ready(True)):
                    raise RuntimeError('安全出口、CAN 反馈或 ROS 发布归属异常')
                if not self.ready(self.topic_names(), 'scout' in modules):
                    raise RuntimeError('话题频率、时间戳或 TF 就绪状态丢失')
                now = time.monotonic()
                if self.topic_names() and now >= graph_check_at:
                    self._graph(allowed_nodes)
                    graph_check_at = now + 0.5
        except Cancelled:
            pass
        except Exception as failure:
            error = str(failure)
            self._add_log('console', error)
        finally:
            if feedback:
                feedback.close()
            with self.lock:
                self.phase, self.step = 'STOPPING_SAVING', 'stopping'
                active_ipc = self.ipc_dir is not None
                if active_ipc and 'scout' in self.children:
                    try:
                        self._ipc('estop')
                    except RuntimeError as failure:
                        self._add_log('console', str(failure))
                self.ipc_dir = None
            shutdown_failures = []
            for name in ('rviz', 'scout', 'ekf', 'imu', 'lidar', 'zed', 'safety', 'probe', 'master'):
                child = self.children.get(name)
                if child is not None:
                    try:
                        if not self._terminate(child, 2, name not in {'rviz', 'safety', 'probe'}):
                            shutdown_failures.append(name)
                    except OSError as failure:
                        shutdown_failures.append(f'{name} ({failure})')
            if ipc:
                ipc.cleanup()
            if lock_fd is not None:
                os.close(lock_fd)
            if shutdown_failures:
                error = (error + '；' if error else '') + '进程未确认退出：' + ', '.join(shutdown_failures)
            with self.lock:
                self.children.clear()
                self.phase, self.step = ('ERROR' if error else 'IDLE'), None
                self.error = error
                self.can_protocol = None
                self.safety_at = self.report_at = 0.0
                self.worker = None

    def _wait_for_can(self, feedback):
        deadline = time.monotonic() + self.profile.startup_timeout
        while True:
            self._check_children()
            if self._receive_can(feedback):
                return
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise RuntimeError('等待 新鲜 CAN 反馈 就绪超时')
            self.changed.wait(min(remaining, 0.02))
            self.changed.clear()

    def _receive_can(self, feedback):
        protocol = feedback.sample()
        with self.lock:
            self.can_protocol = protocol
        return bool(protocol)

    def safety_ready(self, connected=False):
        state = self.snapshot()['safety']
        return state.get('ready') and (not connected or state.get('driver_connected'))

    def _graph(self, allowed):
        foreign = self.runtime.graph() - allowed
        if foreign:
            raise RuntimeError('检测到归属不明的 ROS 节点：' + ', '.join(sorted(foreign)))

    def _stage(self, name, command):
        self._check_children()
        with self.lock:
            self.phase, self.step = 'STARTING', name
        self._spawn(name, command)

    def _launch(self, name):
        return ['roslaunch', '--required', str(self.log_directory / (name + '.launch'))]

    @staticmethod
    def _script(name, *args):
        return [sys.executable, str(Path(__file__).with_name(name + '.py')), *args]
