#!/bin/bash
# 清理 Cerberus 仿真相关进程（WSL 上 gzserver 偶尔不退，测试前统一跑一遍）。
# 注意：pkill -f 的 pattern 不要写成会匹配脚本自身命令行的形式；
# 这里放在独立 .sh 里执行，pattern 也不会命中调用它的 shell。
pkill -f "ros2 launch cerberus_sim" 2>/dev/null
pkill -f "lib/cerberus_sim/" 2>/dev/null
pkill -f "ros2 topic pub" 2>/dev/null
pkill -f "ros2 topic echo" 2>/dev/null
pkill -f "ros2 action send_goal" 2>/dev/null
sleep 1
pkill -x gzserver 2>/dev/null
pkill -x gzclient 2>/dev/null
sleep 1
pkill -9 -x gzserver 2>/dev/null
pkill -9 -x gzclient 2>/dev/null
pkill -9 -f "spawn_entity.py" 2>/dev/null
pkill -9 -f "robot_state_publisher" 2>/dev/null
pkill -9 -f "slam_toolbox" 2>/dev/null
pkill -9 -f "nav2_controller" 2>/dev/null
pkill -9 -f "nav2_planner" 2>/dev/null
pkill -9 -f "nav2_bt_navigator" 2>/dev/null
pkill -9 -f "nav2_behaviors" 2>/dev/null
pkill -9 -f "nav2_smoother" 2>/dev/null
pkill -9 -f "nav2_waypoint_follower" 2>/dev/null
pkill -9 -f "nav2_velocity_smoother" 2>/dev/null
pkill -9 -f "nav2_lifecycle_manager" 2>/dev/null
pkill -9 -f "component_container" 2>/dev/null
# 第二阶段全链路节点（精确可执行名，避免 pkill -f 误杀无关进程）
for pat in ros_probe_cpp monitor_node remote_bridge cloud_gateway_node \
           mjpeg_relay chassis_driver byte_tracker_node semantic_projection_node \
           mode_manager follow_person mock_cloud_server mini_mqtt_broker \
           sim_chassis_firmware sim_camera_bridge sim_detector sim_voice_text \
           sim_target_driver sim_chassis_bridge; do
  pkill -9 -f "$pat" 2>/dev/null
done
rm -f /tmp/cerberus_chassis_pty
sleep 1
n=$(pgrep -x gzserver | wc -l)
echo "cleanup done: gzserver=$n"
