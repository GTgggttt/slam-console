import json
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from app.hardware import HardwareRuntime, HardwareSettings
from app.lidar_network import check_lidar_route
from app.slam_registry import default_probe_devices


class LidarNetworkTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.patch = patch('app.lidar_network.NETWORK_DEVICES', self.root)
        self.patch.start()
        self.addCleanup(self.patch.stop)
        for interface in ('eno1', 'enp89s0'):
            device = self.root / interface
            device.joinpath('device').mkdir(parents=True)
            for name, value in {'type': '1', 'operstate': 'up', 'carrier': '1'}.items():
                device.joinpath(name).write_text(value)

    def route(self, entry):
        response = subprocess.CompletedProcess([], 0, json.dumps([entry]), '')
        return patch('app.lidar_network.subprocess.run', return_value=response)

    def test_old_and_new_interfaces_pass_without_starting_processes(self):
        runtime = HardwareRuntime(self.root)
        for interface in ('eno1', 'enp89s0'):
            with self.subTest(interface=interface), self.route({
                    'dev': interface, 'prefsrc': '192.168.1.102'}), patch.object(
                    runtime, 'master_online', return_value=False), patch.object(runtime, 'spawn') as spawn:
                self.assertEqual(check_lidar_route(), f'dev={interface} src=192.168.1.102')
                passed, detail = runtime.preflight(HardwareSettings(modules=['lidar']))
                self.assertTrue(passed, detail)
                self.assertIn(interface, detail)
                spawn.assert_not_called()

    def test_wrong_source_gateway_and_invalid_interface_fail(self):
        for entry in ({'dev': 'enp89s0', 'prefsrc': '10.201.7.234'},
                      {'dev': 'enp89s0', 'prefsrc': '192.168.1.102', 'gateway': '192.168.1.1'},
                      {'dev': '../enp89s0', 'prefsrc': '192.168.1.102'},
                      {'dev': '..', 'prefsrc': '192.168.1.102'}, {}):
            with self.subTest(entry=entry), self.route(entry), self.assertRaisesRegex(
                    RuntimeError, '直连有线网口'):
                check_lidar_route()

    def test_wifi_virtual_and_disconnected_interfaces_fail(self):
        device = self.root / 'enp89s0'
        for changed in ('wireless', 'device', 'operstate', 'carrier', 'type'):
            with self.subTest(changed=changed):
                if changed == 'wireless':
                    device.joinpath(changed).mkdir()
                elif changed == 'device':
                    device.joinpath(changed).rmdir()
                else:
                    device.joinpath(changed).write_text('down' if changed == 'operstate' else '0')
                with self.route({'dev': 'enp89s0', 'prefsrc': '192.168.1.102'}), self.assertRaisesRegex(
                        RuntimeError, '已连接的物理有线网口'):
                    check_lidar_route()
                if changed == 'wireless':
                    device.joinpath(changed).rmdir()
                elif changed == 'device':
                    device.joinpath(changed).mkdir()
                else:
                    device.joinpath(changed).write_text('up' if changed == 'operstate' else '1')

    def test_unreadable_or_unknown_route_fails_preflight(self):
        runtime = HardwareRuntime(self.root)
        with patch.object(runtime, 'master_online', return_value=False):
            for error in (subprocess.TimeoutExpired('ip', 2), OSError('ip 不可用')):
                with self.subTest(error=error), patch('app.lidar_network.subprocess.run', side_effect=error):
                    self.assertFalse(runtime.preflight(HardwareSettings(modules=['lidar']))[0])
            for contents in ('[]', '{}', '[null]', 'not json'):
                with self.subTest(contents=contents), patch('app.lidar_network.subprocess.run', return_value=
                        subprocess.CompletedProcess([], 0, contents, '')):
                    self.assertFalse(runtime.preflight(HardwareSettings(modules=['lidar']))[0])
            self.root.joinpath('enp89s0/carrier').unlink()
            with self.route({'dev': 'enp89s0', 'prefsrc': '192.168.1.102'}):
                self.assertFalse(runtime.preflight(HardwareSettings(modules=['lidar']))[0])

    def test_registry_keeps_device_key_and_uses_same_validation(self):
        for error in (None, RuntimeError('直连有线链路不可用')):
            with self.subTest(error=error), patch('app.slam_registry.check_lidar_route',
                    return_value='dev=enp89s0 src=192.168.1.102', side_effect=error), patch(
                    'app.slam_registry.os.stat', side_effect=FileNotFoundError), patch(
                    'app.slam_registry.Path') as paths, patch('app.slam_registry.subprocess.run',
                    return_value=subprocess.CompletedProcess([], 1, '', '')):
                paths.return_value.is_dir.return_value = False
                device = default_probe_devices()['lidar_eno1']
                self.assertEqual(device['id'], 'lidar_eno1')
                self.assertEqual(device['ok'], error is None)
                self.assertIn('自动识别', device['label'])
                self.assertIn(str(error) if error else 'enp89s0', device['detail'])


class DetectLidarInterfaceTest(unittest.TestCase):
    """网卡名随系统盘变化时（eno1 / enp89s0 / 其他）均应自动识别。"""

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        patcher = patch('app.lidar_network.NETWORK_DEVICES', self.root)
        patcher.start()
        self.addCleanup(patcher.stop)

    def nic(self, name, wired=True, wireless=False, carrier='1'):
        device = self.root / name
        device.mkdir()
        device.joinpath('type').write_text('1')
        device.joinpath('carrier').write_text(carrier)
        if wired or wireless:
            device.joinpath('device').mkdir()
        if wireless:
            device.joinpath('wireless').mkdir()

    def addresses(self, mapping):
        data = [{'ifname': n, 'addr_info': [{'local': a} for a in addrs]} for n, addrs in mapping.items()]
        response = subprocess.CompletedProcess([], 0, json.dumps(data), '')
        return patch('app.lidar_network.subprocess.run', return_value=response)

    def test_any_wired_name_holding_host_ip_is_detected_and_wifi_ignored(self):
        from app.lidar_network import detect_lidar_interface, resolve_lidar_interface
        for name in ('eno1', 'enp89s0', 'enx001122334455'):
            with self.subTest(name=name):
                self.directory.cleanup()
                self.directory = tempfile.TemporaryDirectory()
                self.root = Path(self.directory.name)
                with patch('app.lidar_network.NETWORK_DEVICES', self.root):
                    self.nic(name)
                    self.nic('wlp4s0', wired=False, wireless=True)
                    self.nic('docker0', wired=False)
                    with self.addresses({name: ['192.168.1.102'], 'wlp4s0': ['192.168.1.114']}):
                        self.assertEqual(detect_lidar_interface(), name)
                        self.assertEqual(resolve_lidar_interface('auto'), name)
                        self.assertEqual(resolve_lidar_interface(''), name)
                        self.assertEqual(resolve_lidar_interface('eno7'), 'eno7')

    def test_single_linked_wired_nic_without_address_is_still_found(self):
        from app.lidar_network import detect_lidar_interface
        self.nic('enp89s0')
        self.nic('eno1', carrier='0')
        with self.addresses({'wlp4s0': ['192.168.1.114']}):
            self.assertEqual(detect_lidar_interface(), 'enp89s0')

    def test_ambiguous_or_missing_wired_nic_fails_with_clear_message(self):
        from app.lidar_network import LidarInterfaceError, detect_lidar_interface
        with self.addresses({}), self.assertRaisesRegex(LidarInterfaceError, '未找到物理有线网卡'):
            detect_lidar_interface()
        self.nic('eno1')
        self.nic('enp89s0')
        with self.addresses({}), self.assertRaisesRegex(LidarInterfaceError, '无法唯一确定'):
            detect_lidar_interface()
        with self.addresses({'eno1': ['192.168.1.102'], 'enp89s0': ['192.168.1.102']}), \
                self.assertRaisesRegex(LidarInterfaceError, '多个有线网卡'):
            detect_lidar_interface()
