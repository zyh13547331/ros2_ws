#!/usr/bin/env bash
set +e
echo "== 4G 模块 =="
lsusb | grep -i -E 'quectel|2c7c|copyright'
mmcli -L 2>&1 | head -3
IDX=$(mmcli -L 2>/dev/null | grep -o '/Modem/[0-9]*' | head -1 | tr -dc '0-9')
[ -n "$IDX" ] && mmcli -m "$IDX" 2>/dev/null | grep -E 'state|operator|signal|access tech|ip'

echo
echo "== 拨号连接 =="
nmcli -t -f NAME,TYPE,STATE,DEVICE connection show --active 2>/dev/null
echo "-- wwan0 --"
ip -4 addr show wwan0 2>/dev/null | grep inet
echo "-- 默认路由 --"
ip route | grep default

echo
echo "== 公网出口 =="
curl -s --max-time 8 https://ipinfo.io/ip; echo

echo
echo "== 相机支持的模式 =="
for d in /dev/video0 /dev/video1; do
  [ -e "$d" ] || continue
  echo "-- $d --"
  v4l2-ctl -d "$d" --list-formats-ext 2>/dev/null | head -30
done

echo
echo "== 当前视频/遥测 =="
curl -s --max-time 4 -o /tmp/s.json http://127.0.0.1:8080/api/state
python3 -c "import json;s=json.load(open('/tmp/s.json'));t=s.get('telemetry') or {};print(' net =',t.get('net'));print(' cpu =',t.get('cpu'))"
grep -h 'ROS 源' /tmp/web_cam_ros.log
