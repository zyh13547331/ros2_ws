#!/bin/bash
# 跟随节点 A/B 自动比对：同一台架、同一合成输入，先后跑两版再逐项比对。
#
# 为什么要脚本而不是手工两遍：两版必须用【完全相同的参数覆盖】。
# 手工跑很容易漏掉某个 remap（比如 detections_topic 忘了改），
# 结果被测节点还在订阅真车的 /cerberus/detections，被真实检测污染，
# 比对结论就没意义了。
#
# 用法: bash TOOLS/bench/follow_ab_run.sh [cpp|py|both]
IMPL="${1:-both}"
WS=/root/ros2_ws
# ROS 的 setup.bash 里有未定义变量引用，set -u 会让它在 source 阶段就退出，
# 所以只在 sourcing 期间关掉 nounset。
set +u
source /opt/ros/humble/setup.bash >/dev/null 2>&1
source "$WS/install/setup.bash" >/dev/null 2>&1
set -u
mkdir -p /tmp_ab

# 两版共用的参数覆盖：所有输入/输出话题全部改到 /tmp_ab/*
COMMON_ARGS=(
  -r __node:=fp_ab
  -p detections_topic:=/tmp_ab/det
  -p tracks_topic:=/tmp_ab/tracks
  -p scan_topic:=/tmp_ab/scan
  -p depth_topic:=/tmp_ab/depth
  -p mode_state_topic:=/tmp_ab/mode
  -p nav_cancel_topic:=/tmp_ab/navcancel
  -p status_topic:=/tmp_ab/status
  -p cmd_vel_topic:=/tmp_ab/cmd
  -p camera_info_topic:=/tmp_ab/caminfo
  -p nav_cmd_vel_topic:=/tmp_ab/navcmd
  -p use_nav2:=false
)

kill_node() {
  python3 - <<'PY'
import os, signal, glob
for d in glob.glob('/proc/[0-9]*'):
    pid = d.rsplit('/', 1)[-1]
    if not pid.isdigit() or int(pid) == os.getpid():
        continue
    try:
        cmd = open(d + '/cmdline', 'rb').read().replace(b'\0', b' ').decode('utf-8', 'replace')
    except Exception:
        continue
    if 'follow_person' in cmd and 'fp_ab' in cmd:
        try:
            os.kill(int(pid), signal.SIGKILL)
        except Exception:
            pass
PY
}

run_one() {
  local impl="$1" bin="$2" out="$3" log="$4"
  echo "=== 运行 $impl ==="
  kill_node
  sleep 2
  if [ "$impl" = "py" ]; then
    nohup python3 "$bin" --ros-args "${COMMON_ARGS[@]}" > "$log" 2>&1 &
  else
    nohup "$bin" --ros-args "${COMMON_ARGS[@]}" > "$log" 2>&1 &
  fi
  sleep 10
  python3 "$WS/TOOLS/bench/follow_ab.py" --out "$out" --seconds 8 2>&1 | tail -20
  kill_node
  sleep 2
}

if [ "$IMPL" = "py" ] || [ "$IMPL" = "both" ]; then
  run_one py "$WS/install/cerberus_task/lib/cerberus_task/follow_person" \
    /tmp_ab/py.json /tmp_ab/py_node.log
fi
if [ "$IMPL" = "cpp" ] || [ "$IMPL" = "both" ]; then
  run_one cpp "$WS/install/cerberus_follow_cpp/lib/cerberus_follow_cpp/follow_person" \
    /tmp_ab/cpp.json /tmp_ab/cpp_node.log
fi

if [ -f /tmp_ab/py.json ] && [ -f /tmp_ab/cpp.json ]; then
  echo
  echo "=== 逐项比对 ==="
  python3 "$WS/TOOLS/bench/follow_ab.py" --diff /tmp_ab/py.json /tmp_ab/cpp.json
fi