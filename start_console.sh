#!/usr/bin/env bash
set -eo pipefail

CALLER_DIR="$PWD"
CONSOLE_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
LAN_IFACE=""
INIT_CAN=0
TLS_CERT="${CONSOLE_TLS_CERT:-${UVICORN_SSL_CERTFILE:-}}"
TLS_KEY="${CONSOLE_TLS_KEY:-${UVICORN_SSL_KEYFILE:-}}"
PORT="${CONSOLE_PORT:-8088}"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --init-can)
            INIT_CAN=1
            shift
            ;;
        --allow-chassis-motion)
            export CONSOLE_SCOUT_STATIC_WINDOW=1
            export CONSOLE_SCOUT_MOTION_WINDOW=1
            shift
            ;;
        --allow-remote-chassis-motion)
            export CONSOLE_SCOUT_STATIC_WINDOW=1
            export CONSOLE_SCOUT_MOTION_WINDOW=1
            export CONSOLE_SCOUT_REMOTE_MOTION=1
            shift
            ;;
        --allow-remote-chassis)
            export CONSOLE_SCOUT_REMOTE_CONTROL=1
            shift
            ;;
        --remote-chassis-client)
            if [[ -z "${2:-}" ]]; then
                echo "--remote-chassis-client 需要指定客户端 IP" >&2
                exit 2
            fi
            export CONSOLE_SCOUT_REMOTE_CLIENTS="${CONSOLE_SCOUT_REMOTE_CLIENTS:+${CONSOLE_SCOUT_REMOTE_CLIENTS},}$2"
            shift 2
            ;;
        --lan-interface)
            LAN_IFACE="${2:-}"
            shift 2
            ;;
        --tls-cert)
            TLS_CERT="${2:-}"
            shift 2
            ;;
        --tls-key)
            TLS_KEY="${2:-}"
            shift 2
            ;;
        --port)
            PORT="${2:-}"
            shift 2
            ;;
        -h|--help)
            cat <<'EOF'
SLAM 真机控制台启动脚本（单实例单 worker）

日常车端 Wi-Fi HTTPS 与 CAN 初始化：
   bash start_robot.sh

1) 默认本机回环模式（仅本机 http://127.0.0.1:8088 访问）：
   bash start_console.sh

2) 受信局域网手机/平板 HTTPS 模式（推荐绑定管理 Wi-Fi 如 wlp4s0，不对雷达专网 eno1 开放）：
   bash gen_lan_cert.sh wlp4s0
   bash start_console.sh --lan-interface wlp4s0 \
     --tls-cert ../data/certs/console-lan.crt \
     --tls-key  ../data/certs/console-lan.key
添加 --init-can 可在启动网页前按需启用 can0；需要权限时会提示 sudo。
添加 --allow-chassis-motion 可同时开启 CONSOLE_SCOUT_STATIC_WINDOW=1 与 CONSOLE_SCOUT_MOTION_WINDOW=1（经页面安全确认后允许底盘遥控移动）。
添加 --allow-remote-chassis-motion 可同时开启静态/运动窗口与远程全流程控制（受信局域网已登录 HTTPS 客户端可直接启动 S0/S1/S2/S4 并解锁非零移动，仍受 250 ms 看门狗与限速保护；可选配合 --remote-chassis-client 限制固定 IP）。
添加 --allow-remote-chassis --remote-chassis-client <客户端IP> 可授权指定的已登录 LAN HTTPS 客户端静态启动 S0 Scout；仍需 CONSOLE_SCOUT_STATIC_WINDOW=1 和页面确认，不授权非零运动、S1/S2/S4、急停复位或进程接管。
EOF
            exit 0
            ;;
        *)
            echo "未知参数: $1（使用 --help 查看说明）" >&2
            exit 2
            ;;
    esac
done

if [[ "${CONSOLE_SCOUT_REMOTE_CONTROL:-0}" == "1" ]]; then
    if [[ -z "${CONSOLE_SCOUT_REMOTE_CLIENTS:-}" ]]; then
        echo "远程 S0 Scout 静态启动需要 --remote-chassis-client <客户端IP> 或 CONSOLE_SCOUT_REMOTE_CLIENTS" >&2
        exit 1
    fi
fi
if [[ -n "${CONSOLE_SCOUT_REMOTE_CLIENTS:-}" ]]; then
    python3 -c 'import ipaddress,sys
try:
    addresses = [ipaddress.ip_address(item.strip()) for item in sys.argv[1].split(",")]
    if not addresses or any(a.is_loopback or a.is_unspecified or a.is_multicast for a in addresses):
        raise ValueError("invalid client IP")
except ValueError:
    sys.exit("远程 Scout 客户端必须使用明确的非回环 IP，不接受网段、主机名或通配地址")
' "$CONSOLE_SCOUT_REMOTE_CLIENTS"
fi

if [[ "${UVICORN_WORKERS:-1}" != "1" ]]; then
    echo "错误：认证令牌与会话锁保存在单进程内存，必须使用 UVICORN_WORKERS=1" >&2
    exit 1
fi

if [[ -f /opt/ros/noetic/setup.bash ]]; then
    source /opt/ros/noetic/setup.bash
fi
if [[ -f "$CONSOLE_DIR/../devel/setup.bash" ]]; then
    source "$CONSOLE_DIR/../devel/setup.bash"
fi

BIND_HOST="${CONSOLE_HOST:-127.0.0.1}"
SSL_ARGS=()
PROXY_ARGS=(--no-proxy-headers)
if [[ -n "${CONSOLE_TRUSTED_PROXIES:-}" ]]; then
    PROXY_ARGS=(--proxy-headers --forwarded-allow-ips "${CONSOLE_TRUSTED_PROXIES}")
fi

if [[ -n "$LAN_IFACE" ]]; then
    if [[ ! "$LAN_IFACE" =~ ^[A-Za-z0-9_.-]{1,15}$ ]]; then
        echo "非法网卡名: $LAN_IFACE" >&2
        exit 1
    fi
    if [[ "$LAN_IFACE" == "eno1" ]]; then
        echo "拒绝在雷达直连专网接口 eno1 上开放控制台，请指定管理 Wi-Fi 接口（如 wlp4s0）" >&2
        exit 1
    fi
    if [[ -z "$TLS_CERT" || -z "$TLS_KEY" ]]; then
        echo "启用 --lan-interface 必须提供 TLS 证书与私钥（可先执行 bash gen_lan_cert.sh $LAN_IFACE）" >&2
        exit 1
    fi
    read -r LAN_IP LAN_CIDR < <(python3 - "$LAN_IFACE" <<'PY'
import ipaddress, json, subprocess, sys
iface = sys.argv[1]
res = subprocess.run(["ip", "-4", "-j", "addr", "show", "dev", iface], capture_output=True, text=True)
if res.returncode != 0 or not res.stdout.strip():
    sys.exit(1)
for item in json.loads(res.stdout):
    for addr in item.get("addr_info", []):
        if addr.get("family") == "inet" and addr.get("scope") == "global":
            ip_iface = ipaddress.IPv4Interface(f"{addr['local']}/{addr['prefixlen']}")
            print(str(ip_iface.ip), str(ip_iface.network))
            sys.exit(0)
sys.exit(1)
PY
    ) || {
        echo "网卡 $LAN_IFACE 无可用全局 IPv4 地址，拒绝公开绑定" >&2
        exit 1
    }
    BIND_HOST="$LAN_IP"
    export CONSOLE_MODE="lan"
    export CONSOLE_ALLOWED_HOSTS="${CONSOLE_ALLOWED_HOSTS:-127.0.0.1,localhost,${LAN_IP}}"
    export CONSOLE_TRUSTED_CIDRS="${CONSOLE_TRUSTED_CIDRS:-127.0.0.0/8,::1/128,${LAN_CIDR}}"
    export CONSOLE_REQUIRE_HTTPS_LAN="1"
elif [[ "$BIND_HOST" != "127.0.0.1" && "$BIND_HOST" != "localhost" && "$BIND_HOST" != "::1" ]]; then
    if [[ "$BIND_HOST" == "0.0.0.0" || "$BIND_HOST" == "::" ]]; then
        echo "禁止监听通配地址 ($BIND_HOST)，请显式指定管理网卡 IP（如 192.168.1.114）或使用 --lan-interface" >&2
        exit 1
    fi
    if [[ -z "$TLS_CERT" || -z "$TLS_KEY" ]]; then
        echo "监听局域网地址 ($BIND_HOST) 必须同时配置 TLS 证书与私钥" >&2
        exit 1
    fi
    RESOLVED_CIDR=$(python3 - "$BIND_HOST" <<'PY'
import ipaddress, json, subprocess, sys
target = sys.argv[1]
res = subprocess.run(["ip", "-4", "-j", "addr", "show"], capture_output=True, text=True)
if res.returncode == 0 and res.stdout.strip():
    for item in json.loads(res.stdout):
        for addr in item.get("addr_info", []):
            if addr.get("family") == "inet" and addr.get("local") == target:
                if item.get("ifname") == "eno1":
                    sys.exit(2)
                print(str(ipaddress.IPv4Interface(f"{target}/{addr['prefixlen']}").network))
                sys.exit(0)
print(f"{target}/32")
PY
    ) || {
        echo "拒绝在雷达直连专网接口 eno1 地址 ($BIND_HOST) 上开放控制台" >&2
        exit 1
    }
    export CONSOLE_MODE="lan"
    export CONSOLE_ALLOWED_HOSTS="${CONSOLE_ALLOWED_HOSTS:-127.0.0.1,localhost,${BIND_HOST}}"
    export CONSOLE_TRUSTED_CIDRS="${CONSOLE_TRUSTED_CIDRS:-127.0.0.0/8,::1/128,${RESOLVED_CIDR}}"
    export CONSOLE_REQUIRE_HTTPS_LAN="1"
else
    export CONSOLE_MODE="${CONSOLE_MODE:-local}"
fi

if [[ -n "$TLS_CERT" || -n "$TLS_KEY" ]]; then
    if [[ -z "$TLS_CERT" || -z "$TLS_KEY" ]]; then
        echo "必须同时配置 TLS 证书与私钥" >&2
        exit 1
    fi
    [[ "$TLS_CERT" == /* ]] || TLS_CERT="$CALLER_DIR/$TLS_CERT"
    [[ "$TLS_KEY" == /* ]] || TLS_KEY="$CALLER_DIR/$TLS_KEY"
    if [[ ! -f "$TLS_CERT" || ! -r "$TLS_CERT" ]]; then
        echo "TLS 证书不存在或不可读: $TLS_CERT" >&2
        exit 1
    fi
    if [[ ! -f "$TLS_KEY" || ! -r "$TLS_KEY" ]]; then
        echo "TLS 私钥不存在或不可读: $TLS_KEY" >&2
        exit 1
    fi
    SSL_ARGS=(--ssl-certfile "$TLS_CERT" --ssl-keyfile "$TLS_KEY")
fi

if [[ "$INIT_CAN" == "1" ]]; then
    if "${CONSOLE_PYTHON:-python3}" "$CONSOLE_DIR/scripts/configure_can0.py" --if-present; then
        :
    else
        CAN_STATUS=$?
        if [[ "$CAN_STATUS" != "77" ]]; then
            exit "$CAN_STATUS"
        fi
        printf '需要配置 can0，请在本终端完成 sudo 验证。\n'
        sudo /usr/bin/python3 "$CONSOLE_DIR/scripts/configure_can0.py" --if-present
    fi
fi

if [[ -z ${CONSOLE_PIN:-} ]]; then
    read -r -s -p 'SLAM 真机控制台 PIN（至少 6 个字符）: ' CONSOLE_PIN
    printf '\n'
fi
export CONSOLE_PIN
# RViz provides this switch for its recurring ROS 1 end-of-life dialog.
export DISABLE_ROS1_EOL_WARNINGS=1
cd "$CONSOLE_DIR/backend"
exec "${CONSOLE_PYTHON:-python3}" -m app.server_entry app.main:create_app --factory \
    --workers 1 "${PROXY_ARGS[@]}" --host "$BIND_HOST" --port "$PORT" "${SSL_ARGS[@]}"
