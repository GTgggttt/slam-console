"""Read-only validation of the physical Helios network selected by routing."""
import ipaddress
import json
import re
import subprocess
from pathlib import Path


NETWORK_DEVICES = Path('/sys/class/net')


def check_lidar_route():
    result = subprocess.run(['ip', '-4', '-j', 'route', 'get', '192.168.1.200'],
                            capture_output=True, text=True, check=True, timeout=2)
    routes = json.loads(result.stdout)
    if not isinstance(routes, list) or len(routes) != 1 or not isinstance(routes[0], dict):
        raise RuntimeError('无法确认雷达 192.168.1.200 的唯一路由')
    route = routes[0]
    interface = route.get('dev')
    source = route.get('prefsrc')
    detail = f'dev={interface} src={source}'
    if (not isinstance(interface, str) or not re.fullmatch(r'[A-Za-z0-9_.-]{1,15}', interface)
            or interface in {'.', '..'} or source != '192.168.1.102'
            or route.get('gateway') or route.get('via')):
        raise RuntimeError(f'雷达需要直连有线网口及源地址 192.168.1.102，当前 {detail}')
    device = NETWORK_DEVICES / interface
    try:
        valid = (device.joinpath('device').exists() and not device.joinpath('wireless').exists()
                 and device.joinpath('type').read_text().strip() == '1'
                 and device.joinpath('operstate').read_text().strip() == 'up'
                 and device.joinpath('carrier').read_text().strip() == '1')
    except OSError as error:
        raise RuntimeError(f'无法读取雷达网口链路状态：{detail}，{error}') from error
    if not valid:
        raise RuntimeError(f'雷达需要已连接的物理有线网口：{detail}')
    return detail


AUTO_INTERFACE = 'auto'
LIDAR_HOST_CIDR = '192.168.1.102/24'


class LidarInterfaceError(RuntimeError):
    pass


def _valid_name(name):
    return bool(re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,14}', name))


def _is_wired(device):
    try:
        return (device.joinpath('device').exists() and not device.joinpath('wireless').exists()
                and device.joinpath('type').read_text().strip() == '1')
    except OSError:
        return False


def _has_carrier(device):
    try:
        return device.joinpath('carrier').read_text().strip() == '1'
    except OSError:
        return False


def _ipv4_addresses():
    try:
        result = subprocess.run(['ip', '-4', '-j', 'addr', 'show'], capture_output=True,
                                text=True, check=True, timeout=2)
        return {item['ifname']: {a['local'] for a in item.get('addr_info', []) if a.get('local')}
                for item in json.loads(result.stdout)}
    except (OSError, subprocess.SubprocessError, ValueError, KeyError, TypeError) as error:
        raise LidarInterfaceError(f'无法读取网卡地址：{error}') from error


def detect_lidar_interface(host_cidr=LIDAR_HOST_CIDR):
    """Pick the physical wired NIC for the Helios link, independent of its kernel name.

    Order: wired NIC already holding the host IP; else the only wired NIC with link;
    else the only wired NIC. Wireless/virtual interfaces are never candidates.
    """
    host_ip = str(ipaddress.IPv4Interface(host_cidr).ip)
    try:
        wired = sorted(p.name for p in NETWORK_DEVICES.iterdir() if _valid_name(p.name) and _is_wired(p))
    except OSError as error:
        raise LidarInterfaceError(f'无法枚举网卡：{error}') from error
    if not wired:
        raise LidarInterfaceError('未找到物理有线网卡，请检查雷达网线和网卡驱动')
    addresses = _ipv4_addresses()
    holding = [name for name in wired if host_ip in addresses.get(name, ())]
    if len(holding) == 1:
        return holding[0]
    if len(holding) > 1:
        raise LidarInterfaceError(f'多个有线网卡同时配置了 {host_ip}：{", ".join(holding)}，请手动指定雷达网卡')
    linked = [name for name in wired if _has_carrier(NETWORK_DEVICES / name)]
    if len(linked) == 1:
        return linked[0]
    if len(wired) == 1:
        return wired[0]
    raise LidarInterfaceError(f'无法唯一确定雷达网卡（有线网卡：{", ".join(wired)}），请手动指定')


def resolve_lidar_interface(value, host_cidr=LIDAR_HOST_CIDR):
    if value is None or value.strip().lower() in ('', AUTO_INTERFACE):
        return detect_lidar_interface(host_cidr)
    return value
