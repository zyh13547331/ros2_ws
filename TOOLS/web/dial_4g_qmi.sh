#!/usr/bin/env bash
# 绕过 ModemManager，直接用 qmicli 拨 Quectel 模块（当前实车为 EC20F + 电信卡）
#
#   sudo bash TOOLS/web/dial_4g_qmi.sh              # 诊断 + 拨号（APN 默认 ctnet 电信）
#   sudo APN=cmnet  bash TOOLS/web/dial_4g_qmi.sh    # 移动
#   sudo APN=3gnet  bash TOOLS/web/dial_4g_qmi.sh    # 联通
#   sudo bash TOOLS/web/dial_4g_qmi.sh --diag        # 只诊断，不拨号
#
# 前提：
#   * libqmi-utils 已装（提供 qmicli）。没装就先：apt-get install -y libqmi-utils
#   * 模块在 /dev/cdc-wdm0，网卡 wwan0（lsusb 应见 2c7c:0125）
#
# 实测坑（X5 + EC20F + 电信，2026-11）：
#   1. EC20 raw-ip 模式【不响应 DHCP】，必须用 qmicli --wds-get-current-settings
#      读出地址后手动 ip addr/route 配置。dhclient/udhcpc 会一直超时。
#   2. qmicli 1.32 不再接受 --device-open-net='...|hw-qmi'，且 raw-ip 必须
#      同时给 QoS 选项，否则报 "missing QoS or no-QoS header request"。
#      正确写法：--device-open-net='net-raw-ip|net-no-qos-header'
#   3. --nas-get-serving-system 常报 not-registered 但 AT+CEREG? 已 0,1。
#      判断是否注册用 ttyUSB2 的 AT 命令更准（见 --diag 末尾）。
#   4. wwan0 默认路由 metric 0 会抢走 wlan0 -> 远程 SSH 断。脚本已强制 700。
set +e
[ "$(id -u)" = "0" ] || { echo "请用 sudo 运行"; exit 1; }

APN=${APN:-ctnet}
DEV=/dev/cdc-wdm0
W=wwan0
WWAN_METRIC=${WWAN_METRIC:-700}   # 必须 > wlan0 的 600，否则 4G 抢默认路由
ATPORT=${ATPORT:-/dev/ttyUSB2}
DIAG_ONLY=$([ "${1:-}" = "--diag" ] && echo 1 || echo 0)

say() { echo; echo "===== $* ====="; }

command -v qmicli >/dev/null || {
  echo "缺少 qmicli，先装： apt-get install -y libqmi-utils"; exit 1; }
[ -c "$DEV" ] || { echo "$DEV 不存在，模块没枚举（先查 lsusb | grep 2c7c）"; exit 1; }

say "0. 停掉 MM，避免它抢 QMI 端口"
# 本机通常没装 ModemManager，静默跳过即可
systemctl stop ModemManager 2>/dev/null
pkill -f 'ModemManager --debug' 2>/dev/null
sleep 1

say "1. QMI 设备能通吗"
qmicli -d "$DEV" --dms-get-manufacturer 2>&1 | head -5
qmicli -d "$DEV" --dms-get-model 2>&1 | head -5
qmicli -d "$DEV" --dms-get-revision 2>&1 | head -5

say "2. SIM 卡状态"
qmicli -d "$DEV" --uim-get-card-status 2>&1 | grep -E 'Card state|Slot|Application state|SIM' | head -10

say "3. 当前注册/信号（QMI NAS，可能报不准）"
qmicli -d "$DEV" --nas-get-serving-system 2>&1 | grep -E 'Registration state|Registration|PLMN|Radio' | head -8
qmicli -d "$DEV" --nas-get-signal-info 2>&1 | grep -E 'RSSI|RSRP|LTE' | head -8

say "4. AT 侧真实状态（比 NAS 可靠）"
if [ -c "$ATPORT" ]; then
  stty -F "$ATPORT" 115200 raw -echo 2>/dev/null
  at() { printf '%s\r' "$1" > "$ATPORT"; sleep 1; timeout 2 cat "$ATPORT" | tr -d '\r' | grep -vE '^$|^AT' | head -3; }
  echo "-- CPIN --"; at 'AT+CPIN?'
  echo "-- CEREG --"; at 'AT+CEREG?'
  echo "-- COPS --";  at 'AT+COPS?'
  echo "-- CSQ --";   at 'AT+CSQ'
  echo "-- CGATT --"; at 'AT+CGATT?'
  echo "-- CGDCONT --"; at 'AT+CGDCONT?'
else
  echo "  $ATPORT 不存在，跳过 AT 检查"
fi

say "5. raw-ip 状态（EC20 必须为 Y）"
cat /sys/class/net/$W/qmi/raw_ip 2>/dev/null

[ "$DIAG_ONLY" = "1" ] && { echo; echo "只诊断，未拨号。"; exit 0; }

say "6. 检查是否已有活跃 PDP（有就不重复拨号）"
already=0
if qmicli -p -d "$DEV" --wds-get-packet-service-status 2>/dev/null \
     | grep -qi "connected"; then
  echo "  已有活跃连接，跳过 start-network（重复拨号会报 PolicyMismatch）"
  already=1
fi

if [ "$already" = "0" ]; then
  # 拨号前必须先把网卡 down，否则 qmicli 报 "net interface is up"
  ip link set $W down 2>/dev/null
  [ "$(cat /sys/class/net/$W/qmi/raw_ip 2>/dev/null)" = "Y" ] || echo Y > /sys/class/net/$W/qmi/raw_ip

  dial() {  # dial <start-network参数>
    qmicli -p -d "$DEV" \
      --device-open-net='net-raw-ip|net-no-qos-header' \
      --wds-start-network="$1" \
      --client-no-release-cid 2>&1 | tee /tmp/qmi_dial.log | head -10
  }

  dial "apn=$APN,ip-type=4"
  if grep -qi 'PolicyMismatch\|Policy mismatch' /tmp/qmi_dial.log; then
    echo "  PolicyMismatch -> 改用模块预置 profile 1 重试"
    dial "3gpp-profile=1"
  fi
  if grep -qi 'error' /tmp/qmi_dial.log; then
    echo "  拨号失败，见 /tmp/qmi_dial.log"; exit 1
  fi
fi

say "7. 读 PDP 地址并手工配置（EC20 raw-ip 不响应 DHCP）"
CFG=$(qmicli -p -d "$DEV" --wds-get-current-settings 2>/dev/null)
IP=$(echo   "$CFG" | awk '/IPv4 address:/{print $NF; exit}')
MASK=$(echo "$CFG" | awk '/subnet mask:/{print $NF; exit}')
GW=$(echo   "$CFG" | awk '/gateway address:/{print $NF; exit}')
echo "  ip=$IP mask=$MASK gw=$GW"
if [ -z "$IP" ] || [ -z "$GW" ]; then
  echo "  没读到 PDP 地址，可能是 SIM 未激活/APN 不对（当前 APN=$APN）"; exit 1
fi
PREFIX=$(echo "$MASK" | awk -F. '{n=0; for(i=1;i<=4;i++){v=$i; while(v>0){n+=v%2; v=int(v/2)}} print n}')
ip addr flush dev $W 2>/dev/null
ip addr add "$IP/$PREFIX" dev $W
ip link set $W up
ip route replace "$GW/32" dev $W
# metric 必须大于 wlan0(600)，否则 4G 抢默认路由 -> SSH/Tailscale 断
ip route replace default via "$GW" dev $W metric "$WWAN_METRIC"

sleep 2
say "8. 结果"
ip -4 addr show $W | grep inet || echo "  ✗ $W 没拿到地址"
ip route | grep default
printf '  只走 4G 出口: '
curl -s --max-time 10 --interface $W https://ipinfo.io/ip 2>&1; echo

cat <<'TIP'

常见报错：
  "net interface is up"            -> sudo ip link set wwan0 down
  "missing QoS or no-QoS header"   -> 检查 --device-open-net 是否带 net-no-qos-header
  "unknown device open flags hw-qmi"-> qmicli 1.32+ 已废弃 hw-qmi，删掉
  dhclient/udhcpc 一直超时        -> 正常，EC20 raw-ip 不支持 DHCP，脚本已改为手工配置

NAS 报 not-registered 但 AT+CEREG? 是 0,1 -> 以 AT 为准，可以正常拨号。
想恢复 ModemManager 接管（本机通常没装）： sudo systemctl start ModemManager
注意：4G 的默认路由 metric 已强制 $WWAN_METRIC（>wlan0 600），wifi 始终优先。
TIP
