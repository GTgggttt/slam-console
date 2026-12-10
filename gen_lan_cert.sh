#!/usr/bin/env bash
# Generate a local self-signed ECDSA TLS certificate bound to the chosen LAN interface IPv4 SAN.
# Read-only on network config; writes cert/key only under data/certs/ with 0600 permissions on key.
set -euo pipefail

CONSOLE_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
WORKSPACE_DIR=$(cd -- "$CONSOLE_DIR/.." && pwd)
IFACE="${1:-auto}"

if [[ "$IFACE" == "auto" ]]; then
    IFACE=$(python3 - <<'PY'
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
        echo "用法: bash gen_lan_cert.sh [局域网网卡名，留空或 auto 自动检测无线网卡]" >&2
        echo "当前未检测到具备有效 IPv4 地址的无线网卡，请先连接 Wi-Fi 或显式指定网卡名。" >&2
        exit 1
    }
fi

if [[ ! "$IFACE" =~ ^[A-Za-z0-9_.-]{1,15}$ ]]; then
    echo "网卡名称无效: $IFACE" >&2
    exit 1
fi

LAN_IP=$(python3 - "$IFACE" <<'PY'
import json, subprocess, sys
iface = sys.argv[1]
res = subprocess.run(["ip", "-4", "-j", "addr", "show", "dev", iface], capture_output=True, text=True)
if res.returncode != 0 or not res.stdout.strip():
    sys.exit(1)
data = json.loads(res.stdout)
addrs = [a["local"] for item in data for a in item.get("addr_info", []) if a.get("family") == "inet" and a.get("scope") == "global"]
if not addrs:
    sys.exit(1)
print(addrs[0])
PY
) || {
    echo "无法在网卡 $IFACE 上读取有效的局域网 IPv4 地址，请先连接局域网。" >&2
    exit 1
}

CERT_DIR="$WORKSPACE_DIR/data/certs"
mkdir -p "$CERT_DIR"
chmod 700 "$CERT_DIR"
CERT_FILE="$CERT_DIR/console-lan.crt"
KEY_FILE="$CERT_DIR/console-lan.key"

umask 077
openssl req -x509 -newkey ec -pkeyopt ec_paramgen_curve:prime256v1 -sha256 -days 365 -nodes \
    -keyout "$KEY_FILE" -out "$CERT_FILE" \
    -subj "/CN=SLAM-Console-LAN" \
    -addext "subjectAltName=IP:${LAN_IP},IP:127.0.0.1,DNS:localhost" >/dev/null 2>&1

chmod 600 "$KEY_FILE"
chmod 644 "$CERT_FILE"

echo "已生成局域网 HTTPS 证书（网卡 $IFACE -> IP $LAN_IP）："
echo "  证书: $CERT_FILE"
echo "  私钥: $KEY_FILE (0600)"
echo "启动同局域网手机/桌面 HTTPS 控制台命令："
echo "  bash start_console.sh --lan-interface $IFACE --tls-cert $CERT_FILE --tls-key $KEY_FILE"
