#!/bin/bash
# 重启语音链路（bridge + voice + panel），全部 setsid 脱离，逐个确认
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

pkill -9 -f voice_control_node 2>/dev/null
pkill -9 -f cloud_gateway_node 2>/dev/null
pkill -9 -f 'web/panel.py' 2>/dev/null
pkill -9 -f 'cerberus_monitor remote_bridge' 2>/dev/null
sleep 2

# broker 若不在则补起
if ! pgrep -x mosquitto >/dev/null; then
  printf 'listener 1883 0.0.0.0\nallow_anonymous true\npersistence false\n' > /tmp/mos_q.conf
  setsid nohup /usr/sbin/mosquitto -c /tmp/mos_q.conf >/tmp/mosq.log 2>&1 </dev/null &
  sleep 1
fi

setsid nohup ros2 run cerberus_monitor remote_bridge \
  --ros-args -p mqtt_host:=127.0.0.1 -p mqtt_port:=1883 </dev/null >/tmp/bridge.log 2>&1 &
sleep 3
setsid nohup ros2 run cerberus_voice_cpp voice_control_node </dev/null >/tmp/voice.log 2>&1 &
sleep 3
# 云端咨询网关：接 /cerberus/voice/status 的 consult，POST 云端，失败播离线兜底
setsid nohup ros2 run cerberus_cloud cloud_gateway_node </dev/null >/tmp/gw.log 2>&1 &
sleep 2
setsid nohup python3 ~/ros2_ws/TOOLS/web/panel.py --host 0.0.0.0 --port 8080 \
  --broker 127.0.0.1 --device cerberus_01 </dev/null >/tmp/panel.log 2>&1 &
sleep 12

echo "=== voice 启动横幅 ==="
grep -E 'voice control started|应答|录音已开启|失败|FATAL' /tmp/voice.log | head -5
echo "=== bridge ==="
grep -E '已启动|MQTT connected' /tmp/bridge.log | tail -2
echo "=== gateway ==="
grep -E 'cloud gateway started|失败' /tmp/gw.log | tail -2
echo "=== panel ==="
curl -s --max-time 3 http://127.0.0.1:8080/api/state | head -c 60
echo
echo "=== 话题 ==="
timeout 6 ros2 topic list 2>/dev/null | grep voice
echo RESTART_DONE
