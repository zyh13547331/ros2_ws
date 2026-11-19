#!/usr/bin/env bash
set +e
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"

echo "== USB 设备 =="
lsusb | grep -E '2bc5|10c4|2c7c' || echo "  一个都没了"

echo
echo "== 进程 =="
pgrep -af 'astra_camera_node' | cut -c1-80
pgrep -af 'ydlidar_ros2_driver_node' | cut -c1-80

echo
echo "== ROS 节点 =="
timeout 8 ros2 node list 2>/dev/null | sed 's/^/  /'

echo
echo "== 话题频率 =="
for t in /scan /camera/color/image_raw; do
  echo -n "  $t "
  timeout 4 ros2 topic hz "$t" 2>/dev/null | grep -m1 average || echo "无数据"
done
