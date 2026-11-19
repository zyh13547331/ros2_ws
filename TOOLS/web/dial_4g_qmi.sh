#!/usr/bin/env bash
# 绕过 ModemManager，直接用 qmicli 拨 EC25（MM 认不到模块时的兜底）
#
#   sudo bash TOOLS/web/dial_4g_qmi.sh              # 诊断 + 拨号（APN 默认 cmnet）
#   sudo APN=3gnet bash TOOLS/web/dial_4g_qmi.sh     # 联通/电信
#   sudo bash TOOLS/web/dial_4g_qmi.sh --diag        # 只诊断，不拨号
#
# 前提：libqmi-utils 已装（已确认），模块在 /dev/cdc-wdm0，网卡 wwan0
set +e
[ "$(id -u)" = "0" ] || { echo "请用 sudo 运行"; exit 1; }

APN=${APN:-cmnet}
DEV=/dev/cdc-wdm0
DIAG_ONLY=$([ "${1:-}" = "--diag" ] && echo 1 || echo 0)

say() { echo; echo "===== $* ====="; }

say "0. 停掉 MM，避免它抢 QMI 端口"
systemctl stop ModemManager
sleep 1
pkill -f 'ModemManager --debug' 2>/dev/null
sleep 1

say "1. QMI 设备能通吗"
qmicli -d "$DEV" --dms-get-manufacturer 2>&1 | head -5
qmicli -d "$DEV" --dms-get-model 2>&1 | head -5
qmicli -d "$DEV" --dms-get-revision 2>&1 | head -5

say "2. SIM 卡状态"
qmicli -d "$DEV" --uim-get-card-status 2>&1 | grep -E 'Card state|Slot|Application state|SIM' | head -10

say "3. 当前注册/信号"
qmicli -d "$DEV" --nas-get-serving-system 2>&1 | grep -E 'Registration state|Registration|PLMN|Radio' | head -8
qmicli -d "$DEV" --nas-get-signal-info 2>&1 | grep -E 'RSSI|RSRP|LTE' | head -8

say "4. 期望的数据格式（必须是 raw-ip，qmi_wwan 默认 raw-ip）"
cat /sys/class/net/wwan0/qmi/raw_ip 2>/dev/null

[ "$DIAG_ONLY" = "1" ] && { echo; echo "只诊断，未拨号。"; exit 0; }

say "5. 拨号（APN=$APN）"
# 拨号前必须先把网卡 down，否则 qmicli 报 "net interface is up"
ip link set wwan0 down 2>/dev/null
qmicli -p -d "$DEV" \
  --device-open-net='net-raw-ip|hw-qmi' \
  --wds-start-network="apn=$APN,ip-type=4" \
  --client-no-release-cid 2>&1 | tee /tmp/qmi_dial.log | head -10

say "6. 起网卡并要地址"
ip link set wwan0 up
if command -v udhcpc >/dev/null; then
  udhcpc -i wwan0 -n -q -t 5 2>&1 | tail -5
else
  dhclient -v wwan0 2>&1 | tail -5
fi

sleep 2
say "7. 结果"
ip -4 addr show wwan0 | grep inet || echo "  wwan0 没拿到地址"
ip route | grep default
echo -n "  公网出口: "
curl -s --max-time 8 https://ipinfo.io/ip; echo

cat <<'TIP'

如果第 5 步报 "net interface is up"，先手动：
    sudo ip link set wwan0 down
如果报 CID 相关错误，加 --client-cid=1 重试。
停用后想恢复 MM 接管：
    sudo systemctl start ModemManager
TIP
