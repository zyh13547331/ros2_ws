#!/bin/bash
# 云端网关自测：模拟 awake->consult，看 /cerberus/voice/reply 是否出兜底回复
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=2
pkill -f cloud_gateway_node 2>/dev/null; sleep 1
setsid nohup ros2 run cerberus_cloud cloud_gateway_node </dev/null >/tmp/gw.log 2>&1 &
sleep 5
echo "=== 网关日志 ==="; tail -3 /tmp/gw.log
echo "=== 模拟 awake + consult（云端 192.168.137.1 未起，应 ~6s 后出 offline）==="
ros2 topic pub --once /cerberus/voice/status std_msgs/msg/String \
  "{data: '{\"state\":\"awake\",\"window\":6}'}" >/dev/null 2>&1
ros2 topic pub --once /cerberus/voice/status std_msgs/msg/String \
  "{data: '{\"state\":\"consult\",\"text\":\"有没有可乐\"}'}" >/dev/null 2>&1
timeout 15 ros2 topic echo /cerberus/voice/reply --once 2>/dev/null && echo "FALLBACK_OK" || echo "FALLBACK_FAIL"
tail -3 /tmp/gw.log
