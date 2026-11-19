#!/usr/bin/env bash
set +e
echo "== 设备节点 =="
ls -l /dev/cdc-wdm* /dev/ttyUSB1 2>&1
echo
echo "== 网络接口 =="
ls /sys/class/net
echo
echo "== 内核模块 =="
lsmod | grep -E 'qmi_wwan|option|usb_wwan|cdc_wdm|usbserial' || echo "  相关模块一个都没加载"
echo
echo "== dmesg 里的 EC25/qmi =="
dmesg 2>/dev/null | grep -i -E 'qmi|quectel|cdc-wdm|option' | tail -15
echo
echo "== ModemManager 状态 =="
systemctl is-active ModemManager
journalctl -u ModemManager -n 15 --no-pager 2>/dev/null | tail -15
