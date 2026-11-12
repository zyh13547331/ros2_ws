#!/usr/bin/env bash
# 后台启动 system.launch.py，日志写 /tmp/stack.log，SSH 断开也不退出
# 用法: bash TOOLS/start_stack.sh [extra launch args...]
#   例: bash TOOLS/start_stack.sh localization:=amcl map:=.../room_1029.yaml initial_pose:=0,0,0
set -o pipefail
set +u
source /opt/ros/humble/setup.bash
source "$(cd "$(dirname "$0")/.." && pwd)/install/setup.bash"
set -u

LOG=/tmp/stack.log
: > "$LOG"

setsid nohup ros2 launch cerberus_bringup system.launch.py \
	use_task:=true task_mode:=follow with_monitor:=false rviz:=false \
	"$@" > "$LOG" 2>&1 &
PID=$!
echo "$PID" > /tmp/stack.pid
echo "launch pid=$PID  log=$LOG"

# 等 launch 主进程注册
for _ in $(seq 1 15); do
	sleep 1
	if grep -q 'launch' "$LOG" 2>/dev/null; then break; fi
done

echo "--- 前 12 行 ---"
head -12 "$LOG"