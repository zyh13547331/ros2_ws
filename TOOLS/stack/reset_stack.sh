#!/usr/bin/env bash
# 彻底清理 ROS 现场：杀光节点 + 清 DDS 残留共享内存段
# 用法: bash TOOLS/stack/reset_stack.sh [--deep]
#   --deep  连 ros2 daemon 一起停，并清 /dev/shm/fastrtps_*
set -o pipefail
HARD=

NODES='chassis_driver|ekf_node|slam_toolbox|amcl|map_server|planner_server|controller_server|bt_navigator|behavior_server|smoother_server|waypoint_follower|velocity_smoother|lifecycle_manager|follow_person|mode_manager|byte_tracker|vision_node|semantic_projection|astra_camera|ydlidar|robot_state_publisher|joint_state_publisher|patrol_node|waypoint_node|remote_bridge|mqtt'

echo "== 停 ros2 daemon =="
ros2 daemon stop >/dev/null 2>&1 || true

echo "== 停 launch =="
pkill -f 'ros2 launch' 2>/dev/null || true
sleep 3
pkill -9 -f 'ros2 launch' 2>/dev/null || true

echo "== 停节点 =="
pkill -f "$NODES" 2>/dev/null || true
sleep 5
pkill -9 -f "$NODES" 2>/dev/null || true
sleep 2

echo "== 残留检查 =="
LEFT=$(pgrep -af "$NODES" | grep -v pgrep | wc -l)
if [ "$LEFT" -gt 0 ]; then
	echo "仍有 $LEFT 个进程残留："
	pgrep -af "$NODES" | grep -v pgrep | head -10
fi

echo "== 清 /dev/shm =="
SHM_BEFORE=$(ls /dev/shm 2>/dev/null | wc -l)
rm -rf /dev/shm/fastrtps_* 2>/dev/null || true
rm -rf /dev/shm/sem.* 2>/dev/null || true
SHM_AFTER=$(ls /dev/shm 2>/dev/null | wc -l)
echo "shm 段: $SHM_BEFORE -> $SHM_AFTER"

echo "== 重启 daemon =="
ros2 daemon start >/dev/null 2>&1 || true

echo "== 状态 =="
echo -n "load  : "; cat /proc/loadavg
echo -n "nodes : "; timeout 10 ros2 node list 2>/dev/null | wc -l