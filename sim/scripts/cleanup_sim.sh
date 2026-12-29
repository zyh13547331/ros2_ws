#!/bin/bash
# 清理 Cerberus 仿真相关进程（WSL 上 gzserver 偶尔不退，测试前统一跑一遍）。
# 注意：pkill -f 的 pattern 可能命中调用链上层的命令行（例如测试文件名里
# 恰好包含 mock_cloud_server 等关键字），这里统一用 kill_matching 排除
# 自身及祖先进程，避免把 runner / 外层 shell 杀掉。

self_pid=$$
ancestors=" $$ "
p=$PPID
while [ -n "$p" ] && [ "$p" -gt 1 ]; do
  ancestors="$ancestors$p "
  p=$(awk '{print $4}' "/proc/$p/stat" 2>/dev/null)
  case "$p" in ''|*[!0-9]*) break;; esac
done

kill_matching() {
  pat="$1"
  verbose="$2"
  if [ "$verbose" = "9" ]; then
    for pid in $(pgrep -f -- "$pat" 2>/dev/null); do
      case "$ancestors" in *" $pid "*) continue;; esac
      kill -9 "$pid" 2>/dev/null
    done
  else
    for pid in $(pgrep -f -- "$pat" 2>/dev/null); do
      case "$ancestors" in *" $pid "*) continue;; esac
      kill "$pid" 2>/dev/null
    done
  fi
}

kill_matching "ros2 launch cerberus_sim"
kill_matching "lib/cerberus_sim/"
kill_matching "ros2 topic pub"
kill_matching "ros2 topic echo"
kill_matching "ros2 action send_goal"
sleep 1
pkill -x gzserver 2>/dev/null
pkill -x gzclient 2>/dev/null
sleep 1
pkill -9 -x gzserver 2>/dev/null
pkill -9 -x gzclient 2>/dev/null
kill_matching "spawn_entity.py" 9
kill_matching "robot_state_publisher" 9
kill_matching "slam_toolbox" 9
kill_matching "nav2_controller" 9
kill_matching "nav2_planner" 9
kill_matching "nav2_bt_navigator" 9
kill_matching "nav2_behaviors" 9
kill_matching "nav2_smoother" 9
kill_matching "nav2_waypoint_follower" 9
kill_matching "nav2_velocity_smoother" 9
kill_matching "nav2_lifecycle_manager" 9
kill_matching "component_container" 9
# 第二阶段全链路节点（精确可执行名，避免误杀无关进程）
for pat in ros_probe_cpp monitor_node remote_bridge cloud_gateway_node \
           mjpeg_relay chassis_driver byte_tracker_node semantic_projection_node \
           mode_manager follow_person mock_cloud_server mini_mqtt_broker \
           sim_chassis_firmware sim_camera_bridge sim_detector sim_voice_text \
           sim_target_driver sim_console sim_panel ultrasonic_cloud_node \
           frontier_explorer explore_bridge; do
  kill_matching "$pat" 9
done
rm -f /tmp/cerberus_chassis_pty /tmp/cerberus-mapping.pid /tmp/cerberus-sim-modules /tmp/cerberus_mapping.log
sleep 1
n=$(pgrep -x gzserver | wc -l)
echo "cleanup done: gzserver=$n"
