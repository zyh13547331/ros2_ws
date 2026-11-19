#!/usr/bin/env bash
# 只起雷达 + 相机（无底盘），并做自检
#   bash TOOLS/web/start_sensors.sh          启动并检查
#   bash TOOLS/web/start_sensors.sh --stop   停止
set +e
WS="$HOME/ros2_ws"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

if [ "${1:-}" = "--stop" ]; then
  pkill -f ydlidar_ros2_driver_node
  pkill -f astra_camera_node
  pkill -f 'launch.*astro_pro_plus'
  pkill -f 'launch.*ydlidar_launch'
  echo "传感器进程已停止"
  exit 0
fi

echo "== 摄像头枚举 =="
ros2 run astra_camera list_devices_node 2>&1 | head -8

echo
echo "== 启动雷达（X4, /dev/serial/by-id CP2102, 128000） =="
nohup ros2 launch ydlidar_ros2_driver ydlidar_launch.py stamp_mode:=start \
  >/tmp/sensors_lidar.log 2>&1 &
sleep 6
ros2 lifecycle set /ydlidar_ros2_driver_node configure >/dev/null 2>&1
ros2 lifecycle set /ydlidar_ros2_driver_node activate  >/dev/null 2>&1
echo "  生命周期状态: $(ros2 lifecycle get /ydlidar_ros2_driver_node 2>&1)"

echo
echo "== 启动相机（Astra Pro Plus, 彩色15fps, 关点云） =="
nohup ros2 launch astra_camera astro_pro_plus.launch.xml \
  depth_registration:=true enable_point_cloud:=false \
  enable_colored_point_cloud:=false enable_ir:=false \
  color_fps:=15 depth_fps:=15 publish_tf:=true \
  >/tmp/sensors_cam.log 2>&1 &
sleep 10

echo
echo "== 话题频率自检（各 4 秒） =="
for t in /scan /camera/color/image_raw /camera/depth/image_raw; do
  hz=$(timeout 4 ros2 topic hz "$t" 2>/dev/null | grep -m1 average)
  echo "  $t  ${hz:-无数据}"
done

echo
echo "== 节点 =="
ros2 node list 2>/dev/null | sed 's/^/  /'
echo
echo "日志: /tmp/sensors_lidar.log  /tmp/sensors_cam.log"
