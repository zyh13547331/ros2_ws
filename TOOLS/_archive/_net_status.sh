#!/usr/bin/env bash
set +e
echo "== NM 设备状态 =="
nmcli device status
echo
echo "== 谁在管 wwan0 =="
ls -l /sys/class/net/wwan0/device/driver 2>/dev/null
pgrep -af 'dhclient|udhcpc|qmicli|ModemManager|pppd' || echo "  没有拨号/取地址进程"
echo
echo "== ModemManager =="
systemctl is-active ModemManager
mmcli -L 2>&1 | head -2
echo
echo "== wwan0 地址与路由 =="
ip -4 addr show wwan0 | grep inet
ip route | grep default
echo
echo "== 相机 =="
lsusb | grep 2bc5 || echo "  没有 Orbbec 设备"
