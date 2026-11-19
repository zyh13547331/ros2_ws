#!/usr/bin/env bash
set +e
echo "== wwan0 地址 =="
ip -4 addr show wwan0 | grep inet
echo "== 路由 =="
ip route | grep default
echo "== 走 wwan0 ping =="
ping -c 2 -W 3 -I wwan0 223.5.5.5 2>&1 | tail -2
echo "== 遥测 net =="
curl -s --max-time 4 -o /tmp/s.json http://127.0.0.1:8080/api/state
python3 - <<'EOF'
import json
s = json.load(open('/tmp/s.json'))
t = s.get('telemetry') or {}
print('  net =', t.get('net'))
print('  sensors =', t.get('sensors'))
EOF
echo "== 谁拨的号 =="
pgrep -af 'qmicli|qmi-network|dhclient|udhcpc|ModemManager' | cut -c1-70
mmcli -L 2>&1 | head -2
