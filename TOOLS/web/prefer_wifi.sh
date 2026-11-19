#!/usr/bin/env bash
# 让 wifi 保持默认路由优先级，4G 只做备份（要 sudo）
#
#   sudo bash TOOLS/web/prefer_wifi.sh          # 立即生效
#   sudo bash TOOLS/web/prefer_wifi.sh --install # 装成开机自动执行
#
# 背景：wwan0 拨号后拿到的默认路由 metric 是 0（无 metric），会盖掉 wlan0 的
# default。Tailscale 走 4G 后打洞失败 → ssh / Z: 盘全断。
set +e
[ "$(id -u)" = "0" ] || { echo "请用 sudo 运行"; exit 1; }

WIFI_IP=$(ip -4 -o addr show wlan0 2>/dev/null | awk '{print $4}' | cut -d/ -f1)
WIFI_GW=$(ip route | awk '/^default/ && /wlan0/ {print $3; exit}')
WWAN_GW=$(ip route | awk '/^default/ && /wwan0/ {print $3; exit}')
echo "  wlan0 ip=$WIFI_IP gw=$WIFI_GW"
echo "  wwan0 gw=$WWAN_GW"

fix_routes() {
  [ -n "$WIFI_GW" ] && ip route replace default via "$WIFI_GW" dev wlan0 metric 100
  [ -n "$WWAN_GW" ] && ip route replace default via "$WWAN_GW" dev wwan0 metric 700
  ip route | grep default
}

if [ "${1:-}" = "--install" ]; then
  cat > /etc/NetworkManager/dispatcher.d/90-prefer-wifi <<'EOF'
#!/bin/sh
# wlan0 一有地址就把默认路由优先级拉回最前，避免 4G 抢走
IFACE=$1
ACTION=$2
if [ "$IFACE" = "wlan0" ] && { [ "$ACTION" = "up" ] || [ "$ACTION" = "dhcp4-change" ]; }; then
  GW=$(ip route | awk '/^default/ && /wlan0/ {print $3; exit}')
  [ -n "$GW" ] && ip route replace default via "$GW" dev wlan0 metric 100
  WG=$(ip route | awk '/^default/ && /wwan0/ {print $3; exit}')
  [ -n "$WG" ] && ip route replace default via "$WG" dev wwan0 metric 700
fi
exit 0
EOF
  chmod 755 /etc/NetworkManager/dispatcher.d/90-prefer-wifi
  echo "  已安装 /etc/NetworkManager/dispatcher.d/90-prefer-wifi"
fi

echo "== 应用 =="
fix_routes
echo
echo "验证：curl 走哪个出口"
curl -s --max-time 8 https://ipinfo.io/ip; echo
