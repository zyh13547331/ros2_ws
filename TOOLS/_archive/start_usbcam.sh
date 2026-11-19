#!/usr/bin/env bash
# 彩色视频改用 usb_cam 直接读 /dev/video0（Astra 的彩色口就是普通 UVC）
# astra_camera 在这块板子上 15fps 会 set uvc ctrl error Invalid mode 然后段错误，
# 网页只显示画面不需要深度/点云，用 usb_cam 更轻更稳。
set +e
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"

if [ "${1:-}" = "--stop" ]; then
  pkill -f usb_cam_node
  echo "usb_cam 已停止"
  exit 0
fi

pkill -f astra_camera_node
sleep 1

echo "== 启动 usb_cam（/dev/video0 640x480 MJPEG 15fps） =="
nohup ros2 run usb_cam usb_cam_node_exe --ros-args \
  -p video_device:=/dev/video0 \
  -p image_width:=640 -p image_height:=480 \
  -p pixel_format:=mjpeg -p framerate:=15.0 \
  -p camera_name:=color \
  >/tmp/usb_cam.log 2>&1 &
sleep 6

echo "== 频率 =="
for t in /image_raw /scan; do
  echo -n "  $t  "
  timeout 4 ros2 topic hz "$t" 2>/dev/null | grep -m1 average || echo "无数据"
done

echo
echo "== 日志尾部 =="
tail -5 /tmp/usb_cam.log
