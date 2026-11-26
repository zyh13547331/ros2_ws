#!/usr/bin/env bash
# 传感器可用性与设备映射检查（相机 / 雷达 / 4G）
set +e
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"

echo "== ROS 包 =="
for p in astra_camera astra_camera_msgs ydlidar_ros2_driver usb_cam image_transport; do
  if ros2 pkg prefix "$p" >/dev/null 2>&1; then echo "  OK   $p"; else echo "  MISS $p"; fi
done

echo
echo "== 可用 launch =="
ros2 pkg executables astra_camera 2>/dev/null | head -5
ls "$HOME/ros2_ws/install/astra_camera/share/astra_camera/launch" 2>/dev/null | head -10
ls "$HOME/ros2_ws/install/ydlidar_ros2_driver/share/ydlidar_ros2_driver/launch" 2>/dev/null | head -10

echo
echo "== ttyUSB 归属（CP210x 是雷达，Quectel 是 4G） =="
for d in /dev/ttyUSB*; do
  echo -n "  $d -> "
  udevadm info -q property -n "$d" 2>/dev/null | grep -E 'ID_VENDOR_ID|ID_MODEL=' | tr '\n' ' '
  echo
done

echo
echo "== 4G 出口检查 =="
ip route | grep default
curl -s --max-time 6 -o /dev/null -w '  baidu http=%{http_code} time=%{time_total}s\n' https://www.baidu.com
echo -n "  公网出口 IP: "
curl -s --max-time 6 https://ipinfo.io/ip || echo "(取不到)"
