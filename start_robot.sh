#!/usr/bin/env bash
set -eo pipefail

CONSOLE_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)

# Auto-detect active wireless management interface (e.g. wlp0s20f3 / wlp4s0) unless explicitly overridden.
SKIP_LAN_DETECT=0
for arg in "$@"; do
    case "$arg" in
        --lan-interface|--lan-interface=*|-h|--help)
            SKIP_LAN_DETECT=1
            break
            ;;
    esac
done

LAN_ARGS=()
if [[ "$SKIP_LAN_DETECT" -eq 0 ]]; then
    LAN_IFACE=$(python3 - <<'PY'
import json
import os
import subprocess
import sys

res = subprocess.run(["ip", "-4", "-j", "addr", "show"], capture_output=True, text=True)
if res.returncode != 0 or not res.stdout.strip():
    sys.exit(1)

candidates = []
for item in json.loads(res.stdout):
    name = item.get("ifname", "")
    if not name or name == "lo":
        continue
    flags = set(item.get("flags", []))
    if "LOOPBACK" in flags or "POINTOPOINT" in flags:
        continue
    operstate = str(item.get("operstate", "")).upper()
    if operstate == "DOWN":
        continue
    addrs = [
        a.get("local")
        for a in item.get("addr_info", [])
        if a.get("family") == "inet" and a.get("scope") == "global" and a.get("local")
    ]
    if not addrs:
        continue
    is_wireless = os.path.isdir(f"/sys/class/net/{name}/wireless") or name.startswith(("wl", "wlan"))
    if not is_wireless:
        continue
    rank = (0 if operstate in ("UP", "") else 1, 0 if name == "wlp4s0" else 1, name)
    candidates.append((rank, name))

if not candidates:
    sys.exit(1)

candidates.sort()
print(candidates[0][1])
PY
    ) || {
        echo "未检测到已连接且具备有效 IPv4 地址的无线管理网卡；请先连接 Wi-Fi，或通过 --lan-interface <网卡名> 显式指定。" >&2
        exit 1
    }
    echo "[start_robot] 自动选择无线管理网卡: $LAN_IFACE" >&2
    LAN_ARGS=(--lan-interface "$LAN_IFACE")
fi

# This robot's daily startup profile. Extra CLI options override these defaults.
exec env -u ROS_HOSTNAME -u CONSOLE_HOST -u CONSOLE_ALLOWED_HOSTS -u CONSOLE_TRUSTED_CIDRS \
    CONSOLE_CAN_INSPECTION_PROFILE=scout-mini-v2 \
    ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1 \
    bash "$CONSOLE_DIR/start_console.sh" \
    --init-can "${LAN_ARGS[@]}" --port 8443 \
    --tls-cert "$CONSOLE_DIR/../data/certs/console-lan.crt" \
    --tls-key "$CONSOLE_DIR/../data/certs/console-lan.key" \
    "$@"
