#!/usr/bin/env bash
# 用真实相机画面重启 MJPEG 服务（ROS 话题 -> MJPEG -> 网页）
#   bash TOOLS/web/start_cam_from_ros.sh
#   bash TOOLS/web/start_cam_from_ros.sh --stop
set +e
WS="$HOME/ros2_ws"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

if [ "${1:-}" = "--stop" ]; then
  pkill -f cam_server.py
  echo "cam_server 已停止"
  exit 0
fi

pkill -f cam_server.py
sleep 1
# 按端口再清一次，避免残留进程占着 8090
fuser -k 8090/tcp >/dev/null 2>&1
sleep 1
nohup python3 "$WS/TOOLS/web/cam_server.py" --port 8090 \
  --source ros:/camera/color/image_raw --size 480x360 --quality 12 --fps "${FPS:-10}" \
  >/tmp/web_cam_ros.log 2>&1 &
sleep 8

echo "== 日志 =="
tail -5 /tmp/web_cam_ros.log
echo
echo "== 抓 2 秒看有没有帧 =="
timeout 3 curl -s -o /tmp/frame_ros.mjpeg --max-time 2 http://127.0.0.1:8090/stream.mjpg
python3 - <<'EOF'
import os
p = '/tmp/frame_ros.mjpeg'
n = os.path.getsize(p) if os.path.exists(p) else 0
print(f'  bytes={n}')
EOF
