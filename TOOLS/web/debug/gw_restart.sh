#!/bin/bash
# 只重启云端网关（IP 切换用）
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
pkill -9 -f cloud_gateway_node 2>/dev/null
sleep 2
setsid nohup ros2 run cerberus_cloud cloud_gateway_node </dev/null >/tmp/gw.log 2>&1 &
sleep 5
grep 'gateway started' /tmp/gw.log | tail -1
pgrep -f cloud_gateway_node >/dev/null && echo GW_RUNNING || echo GW_DEAD
