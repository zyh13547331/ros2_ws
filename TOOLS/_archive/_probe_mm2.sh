#!/usr/bin/env bash
set +e
echo "== Quectel 规则是否含 2c7c:0125 =="
ls /usr/lib/udev/rules.d/ | grep -i quectel
grep -rn '2c7c' /usr/lib/udev/rules.d/*quectel* 2>/dev/null | head -10
echo
echo "== wwan0 的 udev 属性（MM 靠这些 tag 认设备） =="
udevadm info -q property /sys/class/net/wwan0 2>/dev/null | grep -E 'ID_MM|ID_USB|ID_VENDOR_ID|ID_MODEL_ID|DEVPATH'
echo
echo "== cdc-wdm0 的 udev 属性 =="
udevadm info -q property /sys/class/usbmisc/cdc-wdm0 2>/dev/null | grep -E 'ID_MM|ID_USB|ID_VENDOR_ID|ID_MODEL_ID'
echo
echo "== MM 进程启动时间 vs 规则安装时间 =="
ps -o lstart= -p $(pgrep -f /usr/sbin/ModemManager | head -1)
stat -c '%y  %n' /usr/lib/udev/rules.d/77-mm-quectel-port-types.rules 2>/dev/null
