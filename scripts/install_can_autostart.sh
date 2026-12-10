#!/usr/bin/env bash
set -euo pipefail
export PATH=/usr/sbin:/usr/bin:/sbin:/bin

CONSOLE_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
SERVICE=slam-console-can.service

if [[ $EUID -ne 0 ]]; then
    printf '请执行一次管理员安装：sudo bash "%s/scripts/install_can_autostart.sh"\n' "$CONSOLE_DIR" >&2
    exit 1
fi

for program in python3 ip systemctl udevadm install; do
    command -v "$program" >/dev/null
done

install -d -m 755 /usr/local/libexec /etc/systemd/system /etc/udev/rules.d
install -o root -g root -m 755 "$CONSOLE_DIR/scripts/configure_can0.py" /usr/local/libexec/slam-console-can0
install -o root -g root -m 644 "$CONSOLE_DIR/systemd/$SERVICE" "/etc/systemd/system/$SERVICE"
install -o root -g root -m 644 "$CONSOLE_DIR/udev/80-slam-console-can.rules" /etc/udev/rules.d/80-slam-console-can.rules

systemctl daemon-reload
udevadm control --reload-rules

if [[ -e /sys/class/net/can0 ]]; then
    # An already-enumerated device will not retrigger SYSTEMD_WANTS on rule reload.
    if ! systemctl restart "$SERVICE"; then
        printf '服务已安装，当前初始化未通过。请查看：journalctl -u %s -n 30 --no-pager\n' "$SERVICE" >&2
        exit 1
    fi
else
    printf 'can0 尚未插入，设备出现后将自动初始化。\n'
fi

printf '已安装 can0 自动初始化，开机及 USB-CAN 重新插入时按 500000 bit/s 启用。\n'
