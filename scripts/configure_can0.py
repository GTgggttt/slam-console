#!/usr/bin/python3
"""Initialize can0 once after enumeration, leaving an active interface intact."""
import argparse
import json
import os
import subprocess
import sys
from pathlib import Path


IP = "/usr/sbin/ip"
INTERFACE = "can0"
BITRATE = 500000


def read_link():
    result = subprocess.run(
        [IP, "-details", "-json", "link", "show", "dev", INTERFACE],
        capture_output=True, text=True, timeout=3, check=True,
    )
    link, = json.loads(result.stdout)
    if link.get("linkinfo", {}).get("info_kind") != "can":
        raise RuntimeError("can0 不是物理 CAN 接口")
    return link


def require_ready(link):
    can = link["linkinfo"].get("info_data", {})
    bitrate = can.get("bittiming", {}).get("bitrate")
    state = can.get("state")
    if "UP" not in link.get("flags", []) or bitrate != BITRATE or state != "ERROR-ACTIVE":
        raise RuntimeError(
            f"can0 尚未就绪：bitrate={bitrate}, state={state}；请检查接口和总线状态"
        )


def configure():
    link = read_link()
    if "UP" in link.get("flags", []):
        require_ready(link)
        print("can0 已就绪：500000 bit/s，ERROR-ACTIVE，跳过初始化")
        return
    if os.geteuid() != 0:
        raise PermissionError("初始化 can0 需要管理员权限")
    can = link["linkinfo"].get("info_data", {})
    if can.get("bittiming", {}).get("bitrate") != BITRATE:
        subprocess.run(
            [IP, "link", "set", "dev", INTERFACE, "type", "can", "bitrate", str(BITRATE)],
            capture_output=True, text=True, timeout=3, check=True,
        )
    subprocess.run(
        [IP, "link", "set", "dev", INTERFACE, "up"],
        capture_output=True, text=True, timeout=3, check=True,
    )
    require_ready(read_link())
    print("can0 初始化完成：500000 bit/s，ERROR-ACTIVE")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--if-present", action="store_true", help="没有 can0 时跳过初始化")
    args = parser.parse_args()
    try:
        if args.if_present and not Path("/sys/class/net/can0").exists():
            print("未检测到 can0，跳过 CAN 初始化")
        else:
            configure()
    except PermissionError as error:
        print(str(error), file=sys.stderr)
        sys.exit(77)
    except subprocess.CalledProcessError as error:
        print((error.stderr or str(error)).strip(), file=sys.stderr)
        sys.exit(1)
    except (RuntimeError, ValueError, OSError, subprocess.TimeoutExpired) as error:
        print(str(error), file=sys.stderr)
        sys.exit(1)
