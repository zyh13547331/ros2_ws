#!/usr/bin/env bash
# 只开 Astra 的彩色流（30fps 是 UVC 支持的模式；15fps 会 Invalid mode 崩）
# 关掉深度/IR/点云，网页显示画面不需要这些
set +e
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"

# 帧率可覆盖：FPS=30 bash TOOLS/web/start_astracam.sh
# UVC 只支持 30fps，10/15fps 会 "Invalid mode" 后段错误，所以默认 30，
# 省资源靠网页侧的 --fps 限帧。
FPS=${FPS:-30}

if [ "${1:-}" = "--stop" ]; then
  pkill -f astra_camera_node
  echo "astra 已停止"
  exit 0
fi

pkill -f usb_cam_node
pkill -f astra_camera_node
sleep 2

nohup ros2 launch astra_camera astro_pro_plus.launch.xml \
  color_fps:="$FPS" color_width:=640 color_height:=480 \
  enable_depth:=false enable_ir:=false \
  enable_point_cloud:=false enable_colored_point_cloud:=false \
  depth_registration:=false publish_tf:=true \
  >/tmp/astra_cam.log 2>&1 &
sleep 10

echo "== 彩色流频率（目标 $FPS）=="
timeout 5 ros2 topic hz /camera/color/image_raw 2>/dev/null | grep -m1 average || echo "  无数据"
echo
echo "== 日志尾部 =="
tail -6 /tmp/astra_cam.log
