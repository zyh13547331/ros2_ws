#!/usr/bin/env bash
# 干净重启相机：杀掉所有 stra 实例 -> 确认 USB 释放 -> 起一个 -> 测频率
set +e
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
# Astra Pro Plus 的 UVC 只支持 30fps；10/15fps 会 "Invalid mode" 后段错误
FPS=${FPS:-30}

echo "== 停所有 astra 实例 =="
for i in 1 2 3; do
  pkill -9 -f astra_camera_node
  sleep 1
  n=$(pgrep -f astra_camera_node | grep -v $$ | wc -l)
  echo "  剩余 $n"
  [ "$n" -eq 0 ] && break
done
pkill -9 -f 'ros2 launch astra_camera'
sleep 2

echo "== USB 占用 =="
fuser -v /dev/bus/usb/005/006 2>&1 | tail -2

echo "== 启动（FPS=$FPS） =="
nohup ros2 launch astra_camera astro_pro_plus.launch.xml \
  color_fps:="$FPS" color_width:=640 color_height:=480 \
  enable_depth:=false enable_ir:=false \
  enable_point_cloud:=false enable_colored_point_cloud:=false \
  depth_registration:=false publish_tf:=true \
  >/tmp/astra_cam.log 2>&1 &
sleep 12

echo "== 频率 =="
timeout 6 ros2 topic hz /camera/color/image_raw 2>/dev/null | grep -m1 average || echo "  无数据"
echo "== 错误行 =="
grep -E 'Invalid mode|died|Resource busy' /tmp/astra_cam.log | tail -3
