#!/usr/bin/env bash
# 一键停掉整条链路（网页 / 视频 / 相机 / 雷达 / bridge / broker）
set +e

echo "== 停网页链路 =="
pkill -f 'TOOLS/web/panel.py'
pkill -f 'cerberus_probe_cpp/ros_probe_cpp'
pkill -f 'cerberus_monitor/remote_bridge'
pkill -f 'TOOLS/web/fake_chassis.py'
pkill -f 'TOOLS/web/cam_server.py'
echo "  完成"

echo "== 停传感器 =="
pkill -9 -f astra_camera_node
pkill -f 'ros2 launch astra_camera'
pkill -f usb_cam_node
pkill -f ydlidar_ros2_driver_node
pkill -f 'ros2 launch ydlidar_ros2_driver'
echo "  完成"

echo "== 停本地 broker =="
pkill -f 'opt/mosquitto/usr/sbin/mosquitto'
echo "  完成"

sleep 2
echo
echo "== 残留检查 =="
n=$(pgrep -af 'panel.py|cam_server|remote_bridge|fake_chassis|astra_camera_node|ydlidar_ros2_driver_node|mosquitto/usr/sbin' | wc -l)
echo "  剩余进程数: $n"
pgrep -af 'panel.py|cam_server|remote_bridge|fake_chassis|astra_camera_node|ydlidar_ros2_driver_node' | sed 's/^/    /'

echo
echo "== 端口检查 =="
ss -lntp 2>/dev/null | grep -E ':8080|:8090|:1883' || echo "  8080/8090/1883 都已释放"
