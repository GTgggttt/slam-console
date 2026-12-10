import os
import shutil
import socket
import subprocess
import sys
import xmlrpc.client
from pathlib import Path
from urllib.parse import urlsplit

from .config_gen import write_mapping_config, write_rviz_config
from .lidar_network import resolve_lidar_interface


class TimedTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 1.0
        return connection


class Runtime:
    def __init__(self, workspace, minimum_free_bytes):
        self.workspace = workspace
        self.minimum_free_bytes = minimum_free_bytes
        self.master_uri = os.environ.get("ROS_MASTER_URI", "http://localhost:11311")

    def environment(self, settings):
        env = dict(os.environ, ROS_MASTER_URI=self.master_uri, PYTHONUNBUFFERED="1",
                   LIDAR_INTERFACE=resolve_lidar_interface(settings.lidar_interface, settings.lidar_host_cidr),
                   LIDAR_ADDRESS=settings.lidar_address,
                   LIDAR_HOST_CIDR=settings.lidar_host_cidr)
        env.pop("CONSOLE_PIN", None)
        return env

    def preflight(self, settings):
        try:
            for directory in (self.workspace / "data", self.workspace / "src/FAST_LIO"):
                free = shutil.disk_usage(directory).free
                if free < self.minimum_free_bytes:
                    return False, "{} 可用空间不足（至少需要 {:.1f} GiB）".format(
                        directory, self.minimum_free_bytes / (1024 ** 3))
                if not os.access(directory, os.W_OK):
                    return False, "{} 不可写".format(directory)
            for name in ("PCD", "Log"):
                directory = self.workspace / "src/FAST_LIO" / name
                if not directory.is_dir() or not os.access(directory, os.W_OK):
                    return False, "{} 不存在或不可写".format(directory)
            result = subprocess.run(
                ["bash", str(self.workspace / "scripts/start_fastlio2.sh"), "--check",
                 "--no-rviz", "--port", settings.imu_port, "--baudrate", str(settings.imu_baudrate)],
                cwd=self.workspace, env=self.environment(settings), stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace", timeout=25,
            )
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
            return False, "预检未完成：{}".format(error)
        return result.returncode == 0, result.stdout.strip()

    def master_online(self):
        try:
            with xmlrpc.client.ServerProxy(self.master_uri, transport=TimedTransport()) as master:
                result = master.getPid("/s3_console")
            return result[0] == 1
        except (OSError, ValueError, xmlrpc.client.Error):
            return False

    def master_command(self):
        address = urlsplit(self.master_uri)
        if (address.scheme != "http" or address.hostname not in {
                "localhost", "127.0.0.1", "::1", socket.gethostname()
        }):
            raise ValueError("现有 ROS Master 不可访问，当前地址不支持启动本地 Master")
        return ["roscore", "-p", str(address.port or 11311)]

    def prepare_config(self, cfg_dir, settings):
        effective = write_mapping_config(self.workspace, cfg_dir, settings.mapping)
        self.make_rviz_config(cfg_dir / "runtime.rviz", settings.rviz)
        return effective

    def make_rviz_config(self, path, settings):
        write_rviz_config(self.workspace, path, settings)

    def stage_commands(self, settings, cfg_dir):
        return {
            "probe": [
                sys.executable, str(Path(__file__).with_name("ros_probe.py")),
                "--cloud-out", str(cfg_dir.parent / "s3_cloud_preview.json"),
            ],
            "lidar": ["roslaunch", "--required", "rslidar_sdk", "start.launch"],
            "imu": ["roslaunch", "--required", "hipnuc_imu", "serial.launch",
                    "port:=" + settings.imu_port, "baudrate:=" + str(settings.imu_baudrate),
                    "frame_id:=imu_link"],
            "adapter": [sys.executable, str(self.workspace / "scripts/helios_to_fastlio.py")],
            "mapping": ["roslaunch", "--required", "--sigint-timeout=120", "--sigterm-timeout=5",
                        str(cfg_dir / "mapping.launch"), "rviz:=false"],
        }

    def rviz_command(self, config):
        if not os.environ.get("DISPLAY"):
            raise RuntimeError("车端控制台未取得 DISPLAY")
        if not config.is_file():
            raise RuntimeError("本轮 RViz 配置不存在")
        return ["rviz", "-d", str(config), "__name:=s3_console_rviz"]

    def spawn(self, command, settings, log_directory):
        env = self.environment(settings)
        env["ROS_LOG_DIR"] = str(log_directory / "ros")
        return subprocess.Popen(command, cwd=self.workspace, env=env, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, encoding="utf-8", errors="replace",
                                start_new_session=True)
