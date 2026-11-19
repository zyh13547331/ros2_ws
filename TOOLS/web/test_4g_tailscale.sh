#!/usr/bin/env bash
# 验证「只走 4G 时 Tailscale 固定 IP 仍然可达」，失败自动恢复路由
#
#   sudo bash TOOLS/web/test_4g_tailscale.sh
#
# 原理：局域网 SSH 走 172.19.16.x 直连，不需要默认路由；
#       因此临时删掉 wlan0 的默认路由是安全的——最坏情况只是上网断，
#       脚本有 trap，退出前一定恢复。
set +e
[ "$(id -u)" = "0" ] || { echo "请用 sudo 运行"; exit 1; }

APN=${APN:-cmnet}
DEV=/dev/cdc-wdm0
WIFI_GW_BACKUP=""

restore() {
  echo
  echo "===== 恢复默认路由 ====="
  if [ -n "$WIFI_GW_BACKUP" ]; then
    ip route replace default via "$WIFI_GW_BACKUP" dev wlan0 metric 100
  fi
  WG=$(ip route | awk '/^default/ && /wwan0/ {print $3; exit}')
  [ -n "$WG" ] && ip route replace default via "$WG" dev wwan0 metric 700
  ip route | grep default
}
trap restore EXIT

say() { echo; echo "===== $* ====="; }

say "1. 等 wwan0 出现（必要时软复位，绝不用 usb_modeswitch -R）"
for i in $(seq 1 10); do
  [ -c "$DEV" ] && [ -e /sys/class/net/wwan0 ] && break
  sleep 2
done
if [ ! -e /sys/class/net/wwan0 ]; then
  echo "  wwan0 不在，软复位 EC25"
  USBDEV=""
  for d in /sys/bus/usb/devices/*; do
    [ "$(cat "$d/idVendor" 2>/dev/null)" = "2c7c" ] && { USBDEV="$d"; break; }
  done
  if [ -n "$USBDEV" ]; then
    echo 0 > "$USBDEV/authorized"; sleep 3; echo 1 > "$USBDEV/authorized"; sleep 12
  else
    echo "  EC25 不在总线上，需要断电重上电"; exit 1
  fi
fi
ls -l "$DEV" 2>&1

say "2. 停 MM 并拨号（APN=$APN）"
systemctl stop ModemManager
sleep 1
ip link set wwan0 down 2>/dev/null
qmicli -p -d "$DEV" --device-open-net='net-raw-ip|hw-qmi' \
  --wds-start-network="apn=$APN,ip-type=4" --client-no-release-cid 2>&1 | tail -4
ip link set wwan0 up

say "3. 取地址"
udhcpc -i wwan0 -n -q -t 5 >/dev/null 2>&1 || dhclient wwan0 >/dev/null 2>&1
sleep 2
ip -4 addr show wwan0 | grep inet || { echo "  wwan0 无地址，放弃"; exit 1; }

say "4. 4G 路由降级 + 备份 wifi 网关"
WWAN_GW=$(ip route | awk '/^default/ && /wwan0/ {print $3; exit}')
[ -z "$WWAN_GW" ] && WWAN_GW=$(ip route | awk '/wwan0/ && /via/ {print $3; exit}')
WIFI_GW_BACKUP=$(ip route | awk '/^default/ && /wlan0/ {print $3; exit}')
echo "  wifi gw=$WIFI_GW_BACKUP  wwan gw=$WWAN_GW"
[ -n "$WWAN_GW" ] && ip route replace default via "$WWAN_GW" dev wwan0 metric 700

say "5. 临时删掉 wlan0 默认路由（模拟热点没了）"
[ -n "$WIFI_GW_BACKUP" ] && ip route del default via "$WIFI_GW_BACKUP" dev wlan0 metric 100 2>/dev/null
ip route | grep default

say "6. 等 Tailscale 重连（最多 40s）"
for i in $(seq 1 20); do
  sleep 2
  if tailscale status 2>/dev/null | grep -q 'orp'; then :; fi
  st=$(tailscale status --json 2>/dev/null | grep -o '"BackendState":"[A-Za-z]*"' | head -1)
  echo "  $st"
  [ "$st" = '"BackendState":"Running"' ] && break
done

say "7. 关键验证"
echo "-- 出口 IP（应为 4G 的运营商 IP）--"
curl -s --max-time 10 https://ipinfo.io/ip; echo
echo "-- Tailscale 固定 IP --"
tailscale ip -4 2>/dev/null
echo "-- 从本机 ping 对端（走 tailscale）--"
tailscale ping -c 3 100.120.141.51 2>&1 | tail -4

echo
echo "判定：若上面出口 IP 是运营商 IP 且 tailscale ping 有回复，"
echo "      说明「没有热点时用同一个 100.77.247.51 远程访问」是可行的。"
echo "      退出后会自动恢复 wifi 默认路由。"
