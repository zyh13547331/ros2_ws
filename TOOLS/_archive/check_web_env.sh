#!/usr/bin/env bash
# 板端 web/视频依赖自检
set +e
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash" 2>/dev/null
echo "== python 模块 =="
for m in aiohttp websockets flask cv2 paho.mqtt.client numpy cv_bridge; do
  python3 -c "import $m" 2>/dev/null && echo "  OK   $m" || echo "  MISS $m"
done
echo "== ROS 包 =="
for p in web_video_server rosbridge_server image_transport astra_camera astra_camera_msgs; do
  if ros2 pkg prefix "$p" >/dev/null 2>&1; then echo "  OK   $p"; else echo "  MISS $p"; fi
done
echo "== apt 可装 =="
apt-cache policy ros-humble-web-video-server 2>/dev/null | head -3
echo "== 网络 =="
ip -4 addr show | grep -E "inet " | grep -v 127.0.0.1
