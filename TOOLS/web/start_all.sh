#!/usr/bin/env bash
# 一键拉起整条链路（干净启动版）
#
#   broker(1883) -> 雷达(/scan) -> 相机(30fps) -> 视频(8090,10fps)
#                -> 假底盘(/odom,/diagnostics) -> remote_bridge(MQTT) -> 面板(8080)
#
#   bash TOOLS/web/start_all.sh
#   bash TOOLS/web/stop_all.sh     # 全停
set +e
WS="$HOME/ros2_ws"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

echo "########## 1/6 broker ##########"
bash "$WS/TOOLS/web/start_local_broker.sh" || exit 1

echo
echo "########## 2/6 雷达 ##########"
pkill -f ydlidar_ros2_driver_node
sleep 1
nohup ros2 launch ydlidar_ros2_driver ydlidar_launch.py stamp_mode:=start \
  >/tmp/sensors_lidar.log 2>&1 &
sleep 7
for i in 1 2 3; do
  ros2 lifecycle set /ydlidar_ros2_driver_node configure  >/dev/null 2>&1
  ros2 lifecycle set /ydlidar_ros2_driver_node activate   >/dev/null 2>&1
  sleep 1
  st=$(ros2 lifecycle get /ydlidar_ros2_driver_node 2>/dev/null)
  echo "  状态: ${st:-未就绪}"
  [ "${st}" = "active" ] && break
done

echo
echo "########## 3/6 相机 ##########"
bash "$WS/TOOLS/web/restart_cam.sh" 2>&1 | grep -E '频率|average|错误|Invalid' | head -4

echo
echo "########## 4/6 视频流 ##########"
bash "$WS/TOOLS/web/start_cam_from_ros.sh" 2>&1 | grep -E 'MJPEG|ROS 源|bytes' | head -4

echo
echo "########## 5/6 假底盘 + bridge + 面板 ##########"
bash "$WS/TOOLS/web/demo_web.sh" 2>&1 | grep -E 'broker|pid=|面板|视频' | head -8

echo
echo "########## 6/6 自检 ##########"
sleep 3
curl -s --max-time 4 -o /tmp/s.json http://127.0.0.1:8080/api/state
python3 - <<'EOF'
import json
try:
    s = json.load(open('/tmp/s.json'))
except Exception as e:
    print('  面板没响应:', e); raise SystemExit(0)
t = s.get('telemetry') or {}
print('  mqtt 连接   =', s.get('connected'))
print('  模式/急停   =', t.get('mode'), '/', t.get('estop'))
print('  位姿        =', t.get('pose'))
print('  雷达        =', t.get('sensors'))
print('  电源        =', t.get('power'))
print('  网络        =', t.get('net'))
EOF
echo
echo "  面板  http://$(hostname -I | awk '{print $1}'):8080/"
echo "  视频  http://$(hostname -I | awk '{print $1}'):8090/"
