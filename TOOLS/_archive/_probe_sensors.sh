#!/usr/bin/env bash
set +e
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"

echo "== 雷达生命周期 =="
ros2 lifecycle get /ydlidar_ros2_driver_node 2>&1

echo
echo "== 雷达日志尾部 =="
tail -12 /tmp/sensors_lidar.log

echo
echo "== 相机日志尾部 =="
tail -12 /tmp/sensors_cam.log

echo
echo "== 相机相关话题 =="
ros2 topic list 2>/dev/null | grep -i camera | head -10
echo
echo "== /scan 是否有人发 =="
ros2 topic info /scan 2>&1 | head -4
