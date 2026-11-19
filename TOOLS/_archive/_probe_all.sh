#!/usr/bin/env bash
set +e
echo "== 4G =="
ip -4 addr show wwan0 | grep inet
ip route | grep default
echo -n "  wwan0 源地址 ping: "
ping -c 2 -W 2 -I wwan0 223.5.5.5 2>&1 | tail -2
echo -n "  公网出口: "
curl -s --max-time 8 https://ipinfo.io/ip; echo
mmcli -L 2>&1 | head -2

echo
echo "== 视频 =="
timeout 3 curl -s -o /tmp/f3.mjpeg --max-time 2 http://127.0.0.1:8090/stream.mjpg
stat -c '  bytes=%s' /tmp/f3.mjpeg
tail -3 /tmp/web_cam_ros.log

echo
echo "== 相机 =="
grep -cE 'Invalid mode|died' /tmp/astra_cam.log
tail -2 /tmp/astra_cam.log | cut -c1-120

echo
echo "== 雷达 =="
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
ros2 lifecycle get /ydlidar_ros2_driver_node 2>&1
