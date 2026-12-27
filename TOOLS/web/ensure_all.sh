#!/usr/bin/env bash
# 幂等健康检查：缺什么补什么（给 systemd timer 每分钟跑一次）
#   bash TOOLS/web/ensure_all.sh          # 检查并修复
#   bash TOOLS/web/ensure_all.sh --report # 只报告不修复
set +e
WS="$HOME/ros2_ws"
REPORT_ONLY=$([ "${1:-}" = "--report" ] && echo 1 || echo 0)
LOG=/tmp/cerberus_ensure.log
ts() { date '+%F %T'; }

fix() {  # fix <描述> <命令...>
  local what=$1; shift
  if [ "$REPORT_ONLY" = "1" ]; then
    echo "$(ts) [缺] $what" | tee -a "$LOG"
  else
    echo "$(ts) [修] $what" | tee -a "$LOG"
    "$@" >>"$LOG" 2>&1
  fi
}

running() { pgrep -f "$1" >/dev/null 2>&1; }
http_ok()  { curl -s -o /dev/null --max-time 3 "$1"; }

# ---- 1. MQTT broker ----
if ! mosquitto_pub -h 127.0.0.1 -p 1883 -t probe/ensure -m x -q 1 >/dev/null 2>&1; then
  fix "broker 没在跑" bash "$WS/TOOLS/web/start_local_broker.sh"
fi

# ---- 2. 雷达 ----
if ! running ydlidar_ros2_driver_node; then
  fix "雷达驱动不在" bash -c "
    source /opt/ros/humble/setup.bash; source $WS/install/setup.bash
    nohup ros2 launch ydlidar_ros2_driver ydlidar_launch.py stamp_mode:=start \
      >/tmp/sensors_lidar.log 2>&1 &
    sleep 8
    ros2 lifecycle set /ydlidar_ros2_driver_node configure >/dev/null 2>&1
    ros2 lifecycle set /ydlidar_ros2_driver_node activate  >/dev/null 2>&1"
fi

# ---- 3. 相机 ----
if ! running astra_camera_node; then
  fix "相机驱动不在" bash "$WS/TOOLS/web/restart_cam.sh"
fi

# ---- 4. 视频流 ----
if ! running TOOLS/web/cam_server.py; then
  fix "MJPEG 服务不在" bash "$WS/TOOLS/web/start_cam_from_ros.sh"
elif ! http_ok http://127.0.0.1:8090/; then
  fix "MJPEG 服务无响应" bash "$WS/TOOLS/web/start_cam_from_ros.sh"
fi

# ---- 5. 假底盘 / bridge / 面板 ----
need_stack=0
running TOOLS/web/fake_chassis.py             || need_stack=1
running cerberus_monitor/remote_bridge        || need_stack=1
running TOOLS/web/panel.py                    || need_stack=1
running cerberus_probe_cpp/ros_probe_cpp      || need_stack=1
if [ "$need_stack" = "1" ]; then
  fix "bridge/面板/探针/假底盘有缺失" bash "$WS/TOOLS/web/demo_web.sh"
elif ! http_ok http://127.0.0.1:8080/; then
  fix "面板无响应" bash "$WS/TOOLS/web/demo_web.sh"
fi

# ---- 6. 路由：wifi 必须优先，否则 4G 抢默认路由会断远程 ----
WIFI_GW=$(ip route | awk '/^default/ && /wlan0/ {print $3; exit}')
WWAN_GW=$(ip route | awk '/^default/ && /wwan0/ {print $3; exit}')
if [ -n "$WWAN_GW" ]; then
  if [ "$(ip route | head -1 | grep -c wwan0)" = "1" ]; then
    echo "$(ts) [告警] 默认路由被 wwan0 抢了，需要 sudo bash TOOLS/web/prefer_wifi.sh" | tee -a "$LOG"
  fi
fi

echo "$(ts) 检查完成" >>"$LOG"
[ "$REPORT_ONLY" = "1" ] && echo "$(ts) 检查完成（只报告）"
