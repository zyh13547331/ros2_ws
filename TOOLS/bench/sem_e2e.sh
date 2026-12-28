#!/bin/bash
# C++ vs Python 语义投影数值对齐：同时起两个节点（remap 到 /t/* 输入、
# 各自输出话题），再跑 TOOLS/bench/sem_compare.py 比对。
cd ~/ros2_ws
# ROS setup.bash 里有未初始化变量，source 期间必须关掉 -u
set +u
source /opt/ros/humble/setup.bash
source install/setup.bash
set -u

YAML=src/cerberus_vision_cpp/config/semantic_projection_params.yaml
# 测试时把 process_rate 提到 20Hz：两节点各自独立定时器，4Hz 下读取瞬间
# 会落在不同逻辑帧（相位竞争），提频后 0.6s 内都处理到最新帧，比对才干净。
RATE="-p process_rate:=20.0"
# 两版共用的输入 remap
IN_REMAP="--ros-args \
  -r /camera/color/camera_info:=/t/camera_info \
  -r /camera/depth/image_raw:=/t/depth \
  -r /cerberus/detections:=/t/detections \
  -r /cerberus/tracks:=/t/tracks"

cleanup(){ pkill -f static_transform_publisher; pkill -f semantic_projection_node; }
cleanup 2>/dev/null
sleep 1

# 静态 TF：camera_link -> base_footprint（与 launch 里 camera_* 一致）
ros2 run tf2_ros static_transform_publisher \
  --x 0.176 --y 0 --z 0.140 --roll 0 --pitch 0 --yaw 0 \
  --frame-id base_footprint --child-frame-id camera_link >/tmp/tf.log 2>&1 &
sleep 2

# Python 版（归档）：直接跑 .py
python3 src/cerberus_vision_cpp/scripts/_archive/semantic_projection_node.py \
  $IN_REMAP -r /semantic_obstacles:=/sem_py \
  -r /semantic_obstacles_static:=/sem_py_static \
  --params-file $YAML $RATE >/tmp/sp_py.log 2>&1 &
# C++ 版
ros2 run cerberus_vision_cpp semantic_projection_node \
  $IN_REMAP -r /semantic_obstacles:=/sem_cpp \
  -r /semantic_obstacles_static:=/sem_cpp_static \
  --params-file $YAML $RATE >/tmp/sp_cpp.log 2>&1 &
sleep 3

python3 TOOLS/bench/sem_compare.py
RC=$?
echo "=== compare rc=$RC ==="
echo "--- cpp log ---"; tail -6 /tmp/sp_cpp.log
echo "--- py log ---"; tail -6 /tmp/sp_py.log
cleanup 2>/dev/null
exit $RC
