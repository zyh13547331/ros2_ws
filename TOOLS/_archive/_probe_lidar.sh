#!/usr/bin/env bash
set +e
echo "== X4.yaml 关键项 =="
grep -E 'port|baudrate|frame_id|angle|range' "$HOME/ros2_ws/src/ydlidar_ros2_driver/params/X4.yaml"
echo
echo "== udev 符号链接 =="
ls -l /dev/ydlidar 2>&1
echo
echo "== launch 生命周期处理 =="
grep -nE 'configure|activate|TimerAction|LifecycleNode' "$HOME/ros2_ws/src/ydlidar_ros2_driver/launch/ydlidar_launch.py"
