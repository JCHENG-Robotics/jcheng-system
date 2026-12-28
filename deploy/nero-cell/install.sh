#!/bin/bash
# 安装 NERO CAN 固定命名与自动启动配置。用法: sudo ./install.sh
# 只安装文件, 不改动当前接口; 重插适配器或重启后生效。
# 卸载: 删除下面两个目标文件, 再执行 udevadm control --reload 和 systemctl daemon-reload
set -euo pipefail
cd "$(dirname "$0")"
if grep -qE '^ +can' /proc/net/can/rcvlist_all 2>/dev/null; then
    echo "有程序正在使用 CAN, 请先停止它再安装" >&2
    exit 1
fi
install -m 644 70-nero-can.rules /etc/udev/rules.d/70-nero-can.rules
install -m 644 nero-can@.service /etc/systemd/system/nero-can@.service
systemctl daemon-reload
udevadm control --reload
echo "已安装, 重插适配器或重启后生效: can_arm1, can_arm2"
