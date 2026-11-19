#!/usr/bin/env bash
# EC25 QMI 端点 hangup 的修复流程
#   sudo bash TOOLS/web/reset_4g.sh          # 代理模式试 -> USB 复位 -> 再试
#   sudo bash TOOLS/web/reset_4g.sh --reset  # 只做 USB 复位
set +e
[ "$(id -u)" = "0" ] || { echo "请用 sudo 运行"; exit 1; }

say() { echo; echo "===== $* ====="; }
try_qmi() {
  echo "-- 代理模式 -(p)--"
  timeout 15 qmicli -p -d /dev/cdc-wdm0 --dms-get-manufacturer 2>&1 | tail -3
  echo "-- 直连模式 --"
  timeout 15 qmicli -d /dev/cdc-wdm0 --dms-get-manufacturer 2>&1 | tail -3
}

say "1. 现状"
ls -l /dev/cdc-wdm* 2>&1
echo "-- qmi_wwan 绑定情况 --"
ls -d /sys/class/net/wwan* 2>/dev/null
echo "-- 最近内核日志 --"
dmesg 2>/dev/null | grep -iE 'qmi|2c7c|cdc-wdm|option|reset' | tail -10

say "2. 先试代理模式（MM 已停）"
systemctl stop ModemManager
pkill -f qmi-proxy 2>/dev/null
sleep 1
try_qmi

if [ "${1:-}" != "--reset" ]; then
  say "3. 判断是否已可用"
  if timeout 15 qmicli -p -d /dev/cdc-wdm0 --dms-get-manufacturer 2>/dev/null | grep -q .; then
    echo "  QMI 已可用，可以跑 dial_4g_qmi.sh 拨号了"
    exit 0
  fi
fi

say "4. USB 软复位（authorized 0/1）"
# 按 VID 找真正的 usb device 目录（不要用 net/wwan0 反推，端口号会变）
USBDEV=""
for d in /sys/bus/usb/devices/*; do
  if [ "$(cat "$d/idVendor" 2>/dev/null)" = "2c7c" ]; then
    USBDEV="$d"; break
  fi
done
if [ -n "$USBDEV" ]; then
  echo "  找到 EC25: $USBDEV"
  echo 0 > "$USBDEV/authorized"
  sleep 3
  echo 1 > "$USBDEV/authorized"
  echo "  已软复位，等待重新枚举 12s"
  sleep 12
else
  # 注意：usb_modeswitch -R 会做一次 USB 硬复位，实测会把 EC25 打到
  # "device not accepting address, error -71" 后从总线上消失，只能断电恢复。
  echo "  EC25 不在总线上（5-1.2 已消失）"
  echo "  这种情况软件救不了，必须断电重上电："
  echo "    1) 整机断电 30s，或拔掉 EC25 的 USB 线再插"
  echo "    2) 上电后 lsusb | grep 2c7c 应有 2c7c:0125"
  echo "  不要再用 usb_modeswitch -R（会重复触发同样的故障）"
  exit 1
fi

say "5. 复位后再看"
ls -l /dev/cdc-wdm* 2>&1
ls -d /sys/class/net/wwan* 2>/dev/null
dmesg 2>/dev/null | grep -iE 'qmi|cdc-wdm|2c7c' | tail -8

say "6. 再试 QMI"
try_qmi

cat <<'TIP'

结果解读：
  * 出现 "Manufacturer: Quectel" -> 通道好了，跑： sudo bash TOOLS/web/dial_4g_qmi.sh
  * 仍是 endpoint hangup       -> SIM 卡座/模块供电问题，断电重插 SIM 后重启板子
  * /dev/cdc-wdm0 不再出现      -> qmi_wwan 没重新绑定，重启板子最省事
TIP
