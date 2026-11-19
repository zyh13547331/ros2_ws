#!/usr/bin/env bash
set +e
echo "== 相关包 =="
dpkg -l 2>/dev/null | grep -E 'ii  (modemmanager|libqmi|libmbim|usb-modeswitch)' | awk '{print "  "$2" "$3}'
echo
echo "== udev 规则文件 =="
find /usr/lib/udev /lib/udev /etc/udev -name '*mm-*.rules' 2>/dev/null | head
echo
echo "== ModemManager 二进制与版本 =="
which ModemManager mmcli
ModemManager --version 2>&1 | head -3
echo
echo "== 进程 =="
pgrep -af ModemManager
echo
echo "== systemd 单元 =="
systemctl status ModemManager --no-pager 2>&1 | head -8
