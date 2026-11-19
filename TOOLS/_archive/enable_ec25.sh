#!/usr/bin/env bash
# 启用板上自带的 Quectel EC25 4G 模块（需要 sudo，会改系统）
#
#   sudo bash TOOLS/enable_ec25.sh                 # 用默认 APN cmnet
#   sudo APN=3gnet bash TOOLS/enable_ec25.sh       # 联通/电信按运营商改
#
# 前置：SIM 卡插好、天线接好。当前 4G 是外置 CPE（wlan0 连它），
# 这个脚本让板子自己拨号，走 wwan0 直连。
set -e
[ "$(id -u)" = "0" ] || { echo "请用 sudo 运行： sudo bash $0"; exit 1; }

APN=${APN:-cmnet}
DEV=/dev/cdc-wdm0

# 只重扫：装完 modemmanager 但 mmcli -L 仍 "No modems were found" 时用
if [ "${1:-}" = "--rescan" ]; then
  udevadm control --reload-rules
  udevadm trigger --subsystem-match=usb
  systemctl restart ModemManager
  sleep 6
  mmcli -L
  echo
  echo "若上面仍无 Modem，看 MM 调试输出："
  echo "  systemctl stop ModemManager && ModemManager --debug 2>&1 | grep -i -E 'cdc-wdm|2c7c|qmi' | head -40"
  exit 0
fi

echo "== 1. 安装 ModemManager / NetworkManager 支持 =="
apt-get update -qq
apt-get install -y -qq modemmanager usb-modeswitch
systemctl enable --now ModemManager
sleep 3

echo "== 2. 让 EC25 从存储模式切到 Modem 模式 =="
# EC25 默认可能挂在 2c7c:0125（已经是 modem 模式）；若枚举成 05c6:9008 需切换
lsusb | grep -i -E 'quectel|2c7c|05c6' || echo "  未找到 EC25，检查 USB 连接"

echo "== 3. 等节点出现 =="
for i in $(seq 1 15); do
  [ -c "$DEV" ] && break
  sleep 2
done
if [ ! -c "$DEV" ]; then
  echo "  $DEV 没出现。可能原因：SIM 没插好 / 模块没上电 / 内核缺 qmi_wwan"
  dmesg | tail -20
  exit 1
fi
echo "  OK $DEV"

echo "== 4. 看模块状态 =="
mmcli -L
IDX=$(mmcli -L | grep -o '/Modem/[0-9]*' | head -1 | tr -dc '0-9')
mmcli -m "$IDX" | grep -E 'state|operator|signal|access' || true

echo "== 5. 建/改拨号连接（APN=$APN）=="
con="cerberus-4g"
nmcli connection show "$con" >/dev/null 2>&1 && \
  nmcli connection modify "$con" gsm.apn "$APN" || \
  nmcli connection add type gsm ifname "$DEV" con-name "$con" apn "$APN"
nmcli connection up "$con" || true

echo "== 6. 结果 =="
ip -4 addr show wwan0 2>/dev/null || echo "  wwan0 无地址，看： journalctl -u ModemManager -n 30"
ip route | grep default
ping -c 2 -W 2 223.5.5.5 && echo "  4G 出口 OK" || echo "  4G 未通"

cat <<'TIP'

提示：
  * 想优先走 4G、wifi 只做备份：
      nmcli connection modify cerberus-4g ipv4.route-metric 50
      nmcli connection modify <wifi名> ipv4.route-metric 600
  * 拨号成功后 remote_bridge 的 telemetry.net 会变成
      {"iface": "wwan0", "cellular": true}
    这是判断"远程链路是否真走 4G"的硬指标。
TIP
