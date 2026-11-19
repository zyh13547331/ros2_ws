#!/usr/bin/env bash
# 板端硬件盘点：相机 / 雷达串口 / 网卡 / 4G
set +e
echo "== 视频设备 =="
ls -l /dev/video* 2>&1 | head -5
v4l2-ctl --list-devices 2>/dev/null | head -10

echo
echo "== 串口（雷达/底盘） =="
ls -l /dev/ttyUSB* /dev/ttyACM* /dev/ttyAMA2 2>&1 | head -8

echo
echo "== USB 设备 =="
lsusb 2>/dev/null

echo
echo "== 网络接口 =="
ip -4 brief addr
echo "-- 默认路由 --"
ip route | grep default

echo
echo "== 4G 模块 =="
mmcli -L 2>&1 | head -3
nmcli -t -f TYPE,STATE,DEVICE device 2>/dev/null | head -8
ls /dev/ttyUSB* 2>/dev/null | head -5

echo
echo "== ROS 设备相关包 =="
for p in astra_camera ydlidar_ros2_driver usb_cam; do
  if ros2 pkg prefix "$p" >/dev/null 2>&1; then echo "  OK   $p"; else echo "  MISS $p"; fi
done
