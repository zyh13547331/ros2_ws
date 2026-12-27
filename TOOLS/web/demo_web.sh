#!/usr/bin/env bash
# 网页联调栈（真实链路版）
#
#   fake_chassis.py   假底盘：出 /odom /diagnostics /mode/state + 急停等 service
#   remote_bridge.py  真 bridge：MQTT <-> ROS，发 telemetry/ack/event
#   panel.py          网页：HTTP + MQTT
#   视频              见 start_cam_from_ros.sh（真实相机 -> :8090）
#
# 起后浏览器打开 http://<车IP>:8080
#
#   bash TOOLS/web/demo_web.sh          # 启动（假底盘，演示用）
#   REAL_CHASSIS=1 bash TOOLS/web/demo_web.sh   # 真底盘：不起 fake_chassis，
#                                    需先自行启动 chassis_driver（订阅 cmd_vel）
#   bash TOOLS/web/demo_web.sh --stop   # 停止
#   BROKER=100.103.205.8 bash TOOLS/web/demo_web.sh   # 换远程 broker
set -u

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BROKER=${BROKER:-127.0.0.1}
PORT=${PORT:-8080}
CAMPORT=${CAMPORT:-8090}
PROBE_PORT=${PROBE_PORT:-8095}
DEVICE=${DEVICE:-cerberus_01}
REAL_CHASSIS="${REAL_CHASSIS:-0}"
PY=python3

have() { pgrep -f "$1" >/dev/null 2>&1; }

if [ "${1:-}" = "--stop" ]; then
  pkill -f 'TOOLS/web/fake_chassis.py'      >/dev/null 2>&1
  pkill -f 'cerberus_probe_cpp/ros_probe_cpp' >/dev/null 2>&1
  pkill -f 'cerberus_monitor_cpp/remote_bridge' >/dev/null 2>&1
  pkill -f 'TOOLS/web/panel.py'             >/dev/null 2>&1
  echo "已停止 web 联调进程"
  exit 0
fi

# 清一下上一轮残留占着端口的进程
fuser -k "$PORT"/tcp >/dev/null 2>&1
fuser -k "${PROBE_PORT:-8095}"/tcp >/dev/null 2>&1
pkill -f 'TOOLS/web/fake_chassis.py'      >/dev/null 2>&1
pkill -f 'cerberus_probe_cpp/ros_probe_cpp' >/dev/null 2>&1
pkill -f 'cerberus_monitor_cpp/remote_bridge' >/dev/null 2>&1
sleep 1

echo "== broker 连通性 =="
if mosquitto_pub -h "$BROKER" -t probe/web/up -m ok -q 1 >/dev/null 2>&1; then
  echo "  OK   $BROKER:1883"
else
  echo "  FAIL $BROKER:1883 连不上"
  echo "  本机没装 broker，且 sudo 需要密码时，用远程 broker："
  echo "     BROKER=100.103.205.8 bash TOOLS/web/demo_web.sh"
  echo "  或自己装一个： sudo apt install -y mosquitto && sudo systemctl start mosquitto"
  exit 1
fi

echo "== 启动 =="
# 以下进程都要 ROS 环境（setup.bash 里有未定义变量，会被 set -u 打到）
set +u
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash" 2>/dev/null
set -u
# teleop_topic 必须与 mode_manager 的 source_teleop 一致（都是 cmd_vel_teleop），
# 否则网页速度进了 /cmd_vel，仲裁器在 follow/waypoint 模式下只转发别的源，
# 表现为「网页按方向键车不动」。teleop_mode=teleop 让接管时自动切模式。
nohup ros2 run cerberus_monitor_cpp remote_bridge --ros-args \
  -p broker_host:="$BROKER" -p device_id:="$DEVICE" \
  -p teleop_topic:=cmd_vel_teleop -p teleop_mode:=teleop \
  -p telemetry_interval:=2.0 >/tmp/web_bridge.log 2>&1 &
echo "  remote_bridge pid=$!"
# 建图/地图/系统清单探针：只监听本机，panel 经 /probe/* 反代。
# 探针挂了不影响遥控/遥测（MQTT 链路独立）。
nohup ros2 run cerberus_probe_cpp ros_probe_cpp --host 127.0.0.1 --port "$PROBE_PORT" \
  >/tmp/web_probe.log 2>&1 &
echo "  ros_probe    pid=$!"
nohup $PY "$WS/TOOLS/web/panel.py" --host 0.0.0.0 --port "$PORT" \
  --broker "$BROKER" --device "$DEVICE" --probe "http://127.0.0.1:$PROBE_PORT" \
  >/tmp/web_panel.log 2>&1 &
echo "  panel        pid=$!"

if [ "$REAL_CHASSIS" = "1" ]; then
  # 真底盘模式：不拉 fake_chassis，网页 teleop 经 remote_bridge 发 cmd_vel，
  # 由真实 chassis_driver 接收。稍等节点注册后再检查。
  sleep 3
  if ros2 node list 2>/dev/null | grep -q '/chassis_driver'; then
    echo "  chassis      真实底盘在线（/chassis_driver），未启动 fake_chassis"
  else
    echo "  [警告] 没找到 /chassis_driver 节点！请先在另一个终端启动："
    echo "         ros2 launch cerberus_chassis chassis_driver.launch.py"
    echo "       否则网页遥控没有接收方。"
  fi
else
  nohup $PY "$WS/TOOLS/web/fake_chassis.py" >/tmp/web_fake_chassis.log 2>&1 &
  echo "  fake_chassis pid=$!"
fi

sleep 2
IP=$(hostname -I | awk '{print $1}')
echo
echo "面板   http://$IP:$PORT/"
echo "视频   http://$IP:$CAMPORT/"
echo "日志   /tmp/web_{fake_chassis,bridge,panel}.log"
echo
tail -n 3 /tmp/web_bridge.log /tmp/web_panel.log 2>/dev/null
