#!/usr/bin/env bash
# 后台启动 system.launch.py，日志写 /tmp/stack.log，SSH 断开也不退出
# 用法: bash TOOLS/stack/start_stack.sh [extra launch args...]
#   已有栈在跑时本脚本会拒绝启动；确需强行叠加（调试用）：
#     FORCE_START=1 bash TOOLS/stack/start_stack.sh ...
#   例: bash TOOLS/stack/start_stack.sh localization:=amcl map:=.../room_1029.yaml initial_pose:=0,0,0
set -o pipefail
set +u
source /opt/ros/humble/setup.bash
source "$(cd "$(dirname "$0")/.." && pwd)/install/setup.bash"
set -u

# ---- 单实例守卫 ----
# 踩过的坑：上一次 stop_stack.sh 没清干净就再起一套，会出现 2~3 个
# chassis_driver 同时读 /dev/ttyS1、多个 astra_camera 抢同一台相机，
# 表现为 load average 60+、CPU 却只用了 45%，底盘数据全是乱的。
# 这类故障从 bag 里完全看不出来，只能靠启动前拦住。
if [ "${FORCE_START:-0}" != "1" ]; then
	RUNNING=$(pgrep -f 'bin/ros2[ ]launch' 2>/dev/null | tr '\n' ' ')
	if [ -n "$RUNNING" ]; then
		echo "[拒绝] 已有 ros2 launch 在运行：pid $RUNNING" >&2
		echo "       先执行 bash TOOLS/stack/stop_stack.sh；强行启动加 FORCE_START=1" >&2
		exit 1
	fi
	# launch 已死但节点没退（孤儿）：同样会抢串口，必须拦住
	if pgrep -x chassis_driver >/dev/null 2>&1; then
		echo "[拒绝] 检测到残留 chassis_driver（/dev/ttyS1 仍被占用）" >&2
		echo "       先执行 bash TOOLS/stack/stop_stack.sh" >&2
		exit 1
	fi
fi

LOG=/tmp/stack.log
: > "$LOG"

setsid nohup ros2 launch cerberus_bringup_cpp system.launch.py \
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