"""Read-only Scout feedback. Locally produced CAN frames are excluded."""
import ctypes
import hashlib
import json
import re
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path


FRAME = struct.Struct("=IB3x8s")
PROTOCOL_IDS = {"v1": (0x151, 0x131), "v2": (0x211, 0x221)}
FEEDBACK_IDS = {0x151, 0x131, 0x211, 0x221, 0x241}
CAN_TIMEOUT = 0.25
V2_VEHICLE_STATES = {0x00, 0x01, 0x02}
V2_CONTROL_MODES = {0x00, 0x01, 0x02, 0x03}
AMBIGUOUS_SYSTEM = -1
SCOUT_MINI_V2_INSPECTION = 'scout-mini-v2'


def _selected_scout_runtime():
    import roslib.packages
    import rospkg

    packages = rospkg.RosPack()
    nodes = {Path(name).resolve() for name in
             roslib.packages.find_node('scout_base', 'scout_base_node', rospack=packages) or []}
    if len(nodes) != 1:
        raise ValueError('无法唯一解析 scout_base_node')
    node = nodes.pop()
    linked = subprocess.run(['ldd', str(node)], capture_output=True, text=True,
                            check=True, timeout=3)
    libraries = re.findall(r'^\s*libugv_sdk\.so\s+=>\s+(/\S+)', linked.stdout, re.MULTILINE)
    if len(libraries) != 1:
        raise ValueError('无法唯一解析 Scout 使用的 libugv_sdk.so')
    return {'node': node, 'sdk': Path(libraries[0]).resolve(),
            'scout_base': Path(packages.get_path('scout_base')).resolve(),
            'ugv_sdk': Path(packages.get_path('ugv_sdk')).resolve(),
            'scout_bringup': Path(packages.get_path('scout_bringup')).resolve()}


def _probe_v1_decoder(library):
    class CanFrame(ctypes.Structure):
        _fields_ = [('identifier', ctypes.c_uint32), ('length', ctypes.c_uint8),
                    ('padding', ctypes.c_uint8 * 3), ('data', ctypes.c_uint8 * 8)]

    loaded = ctypes.CDLL(str(library))
    decode = loaded.DecodeCanFrameV1
    decode.argtypes = [ctypes.POINTER(CanFrame), ctypes.c_void_p]
    decode.restype = ctypes.c_bool
    frame = CanFrame.from_buffer_copy(FRAME.pack(0x211, 8, bytes.fromhex('00 00 00 f8 00 00 00 00')))
    message = ctypes.create_string_buffer(4096)
    # Exercise the actual selected shared library, including valid zero checksum.
    for received in range(256):
        frame.data[7] = received
        if decode(ctypes.byref(frame), message) != (received == 0x13):
            return False
    frame.data[3], frame.data[6], frame.data[7] = 0, 0xe5, 0
    if not decode(ctypes.byref(frame), message):
        return False
    for length in (0, 7, 9, 15):
        frame.length = length
        if decode(ctypes.byref(frame), message):
            return False
    return True


def _strict_v1_decoder(library):
    # A broken foreign decoder must not crash the console or safety worker.
    result = subprocess.run(
        [sys.executable, str(Path(__file__).resolve()), '--verify-v1-sdk', str(library)],
        capture_output=True, text=True, timeout=3,
    )
    return result.returncode == 0 and result.stdout.strip() == 'strict-v1-verified'


def runtime_checksum_validation(workspace=None):
    """Require an independently validated node/SDK build pair before relaxing auto."""
    workspace = Path(workspace) if workspace is not None else Path(__file__).resolve().parents[3]
    receipt = workspace / 'console/runtime/scout_can_validation.json'
    try:
        if not receipt.is_file() or receipt.is_symlink():
            return False, '尚未安装经过离线验证的 Scout/SDK 配套构建记录'
        record = json.loads(receipt.read_text(encoding='utf-8'))
        if (record.get('schema_version') != 1
                or record.get('checks') != {'v1_receive': True, 'unknown_exit': True, 'zero_output': True}):
            return False, 'Scout/SDK 构建记录缺少完整接收、Unknown 退出或零速验证'
        selected = _selected_scout_runtime()
        expected = {
            'scout_base': workspace / 'src/scout_ros/scout_base',
            'scout_bringup': workspace / 'src/scout_ros/scout_bringup',
            'ugv_sdk': workspace / 'src/ugv_sdk',
            'node': workspace / 'devel/lib/scout_base/scout_base_node',
            'sdk': workspace / 'devel/lib/libugv_sdk.so',
        }
        if any(selected[name] != path.resolve() for name, path in expected.items()):
            return False, 'ROS 选中的 Scout/SDK 来源与已验证工作区不一致'
        for name in ('node', 'sdk'):
            digest = hashlib.sha256(selected[name].read_bytes()).hexdigest()
            if record.get('sha256', {}).get(name) != digest:
                return False, f'Scout/SDK 实际构建摘要不匹配：{name}'
        if not _strict_v1_decoder(selected['sdk']):
            return False, '实际 SDK 未通过 V1 校验和/DLC 接收自检'
        return True, None
    except Exception as error:
        return False, f'无法验证实际 Scout/SDK 构建：{type(error).__name__}: {error}'


def check_interface():
    result = subprocess.run(["ip", "-details", "-json", "link", "show", "dev", "can0"],
                            capture_output=True, text=True, timeout=2)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or "can0 不可用")
    link, = json.loads(result.stdout)
    info = link.get("linkinfo", {})
    can = info.get("info_data", {})
    if (info.get("info_kind") != "can" or "UP" not in link.get("flags", [])
            or can.get("state") != "ERROR-ACTIVE"
            or can.get("bittiming", {}).get("bitrate") != 500000):
        raise RuntimeError("can0 需要已配置的 500000 bit/s 和 ERROR-ACTIVE 状态")


def _classify_feedback(frame, flags, profile='auto', strict_v1=False):
    if len(frame) != FRAME.size or flags & (socket.MSG_DONTROUTE | socket.MSG_TRUNC):
        return None
    can_id, length, payload = FRAME.unpack(frame)
    if can_id not in FEEDBACK_IDS or length != 8:
        return None
    if can_id in PROTOCOL_IDS["v1"] or can_id == PROTOCOL_IDS["v2"][0]:
        checksum = ((can_id & 0xff) + (can_id >> 8) + length + sum(payload[:-1])) & 0xff
        if can_id in PROTOCOL_IDS["v1"]:
            return can_id if payload[-1] == checksum else None
        vehicle_state, control_mode = payload[:2]
        if vehicle_state not in V2_VEHICLE_STATES or control_mode not in V2_CONTROL_MODES:
            return None
        if profile == SCOUT_MINI_V2_INSPECTION:
            if (vehicle_state not in {0, 2} or not any(payload[2:4])
                    or payload[4] or payload[6] or payload[5] & 0x80
                    or payload[-1] == checksum):
                return AMBIGUOUS_SYSTEM
            return can_id
        # Legacy SDKs accept any nonzero computed checksum. Until the actual
        # node/SDK pair is verified, keep excluding those legacy dual decodes.
        # Corrected SDKs exclude only a wire-valid V1 checksum, including zero.
        if ((strict_v1 and payload[-1] == checksum)
                or (not strict_v1 and (checksum or payload[-1] == 0))):
            return AMBIGUOUS_SYSTEM
    if profile == SCOUT_MINI_V2_INSPECTION:
        if can_id == 0x221 and any(payload[4:]):
            return None
        if can_id == 0x241 and (payload[6] or any(abs(value) > 100 for value in struct.unpack('5b', payload[1:6]))):
            return None
    return can_id


def feedback_id(frame, flags):
    identifier = _classify_feedback(frame, flags)
    return None if identifier == AMBIGUOUS_SYSTEM else identifier


class CanFeedback:
    profile = 'auto'

    def __init__(self, profile='auto'):
        if profile not in {'auto', SCOUT_MINI_V2_INSPECTION}:
            raise ValueError('未知的 S0 CAN 只收配置：' + str(profile))
        self.profile = profile
        self.strict_v1, self.validation_error = (
            runtime_checksum_validation() if profile == 'auto' else (False, None))
        self.runtime_validated = self.strict_v1
        self.socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            mask = socket.CAN_EFF_FLAG | socket.CAN_RTR_FLAG | socket.CAN_SFF_MASK
            filters = b"".join(struct.pack("=II", identifier, mask)
                               for identifier in sorted(FEEDBACK_IDS))
            self.socket.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
            self.socket.bind(("can0",))
            self.socket.setblocking(False)
        except BaseException:
            self.close()
            raise
        self.arrivals = {}
        self.polled = None

    def close(self):
        self.socket.close()

    def sample(self, now=None):
        now = time.monotonic() if now is None else now
        previous_poll = self.polled
        gap = previous_poll is None or now - previous_poll >= CAN_TIMEOUT
        self.polled = now
        received = set()
        for count in range(129):
            try:
                frame, _, flags, _ = self.socket.recvmsg(FRAME.size)
            except BlockingIOError:
                if gap:
                    self.arrivals.clear()
                else:
                    # Frames arrived after the preceding drain. Use that lower bound
                    # so queued frames cannot appear newer than their actual reception.
                    self.arrivals.update(dict.fromkeys(received, previous_poll))
                return self.protocol(now)
            if count == 128:
                break
            identifier = _classify_feedback(frame, flags, self.profile,
                                           getattr(self, 'strict_v1', False))
            if identifier is not None:
                received.add(identifier)
        # A saturated queue (>128 unread frames) is not evidence of timely feedback.
        self.arrivals.clear()
        return None

    def _recent(self, now):
        return {identifier for identifier, stamp in self.arrivals.items()
                if now - stamp < CAN_TIMEOUT}

    @property
    def diagnostic(self):
        if self.polled is None:
            return None
        recent = self._recent(self.polled)
        if self.profile == SCOUT_MINI_V2_INSPECTION:
            if recent & {0x151, 0x131}:
                return 'S0 只收配置为 Scout Mini V2，但检测到 V1 反馈，拒绝混合协议'
            missing = {0x211, 0x221, 0x241} - recent
            if missing:
                names = ', '.join(hex(identifier) for identifier in sorted(missing))
                return f'S0 V2 只收点检缺少新鲜且符合所选线格式的反馈：{names}'
            return None
        if AMBIGUOUS_SYSTEM in recent and PROTOCOL_IDS["v2"][0] not in recent:
            detail = "CAN 0x211 可同时解释为 V1 应答和 V2 系统帧，缺少可区分的新鲜系统反馈"
            if getattr(self, 'validation_error', None):
                detail += '；S1/Scout 需要配套修复并验证实际驱动与 SDK：' + self.validation_error
            return detail
        return None

    def protocol(self, now):
        recent = self._recent(now)
        if (recent & {0x151, 0x131}) and (recent & {0x211, 0x221, 0x241}):
            return None
        if self.profile == SCOUT_MINI_V2_INSPECTION:
            return 'v2' if {0x211, 0x221, 0x241} <= recent else None
        return next((version for version, identifiers in PROTOCOL_IDS.items()
                     if set(identifiers) <= recent), None)


if __name__ == '__main__':
    import resource

    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    if len(sys.argv) != 3 or sys.argv[1] != '--verify-v1-sdk':
        sys.exit(2)
    try:
        verified = _probe_v1_decoder(Path(sys.argv[2]))
    except Exception:
        verified = False
    if verified:
        print('strict-v1-verified')
    sys.exit(0 if verified else 1)
