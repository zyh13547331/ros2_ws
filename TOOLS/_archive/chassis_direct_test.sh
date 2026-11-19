#!/usr/bin/env bash
# 临时暂停 mode_manager，让 /cmd_vel_mux 只由本脚本驱动，测底盘是否被执行。
#
# 为什么需要它：完整栈里 mode_manager 以 20 Hz 往 cmd_vel_mux 写 0（跟随未激活时），
# 直接 ros2 topic pub / chassis_test 发的指令会被它冲掉，测出来永远「不动」。
# 用 SIGSTOP 暂停而不是 kill：不销毁节点、不碰串口，测完 -CONT 原样恢复。
#
# 用法: bash TOOLS/chassis_direct_test.sh [速度] [秒数]
set -o pipefail
set +u
source /opt/ros/humble/setup.bash
source "$(cd "$(dirname "$0")/.." && pwd)/install/setup.bash"
set -u

SPEED=${1:-0.15}
SECONDS_ARG=${2:-4}

MPID=$(pgrep -f 'cerberus_task/mode_manager' | head -1)
if [ -z "$MPID" ]; then
	echo "[WARN] 没找到 mode_manager，可能栈没起；直接测"
	MPID=
else
	echo "暂停 mode_manager (pid=$MPID)"
	kill -STOP "$MPID"
fi

cleanup() {
	if [ -n "$MPID" ]; then
		kill -CONT "$MPID" 2>/dev/null
		echo "已恢复 mode_manager"
	fi
}
trap cleanup EXIT INT TERM

sleep 1
python3 "$(cd "$(dirname "$0")" && pwd)/chassis_test.py" \
	--speed "$SPEED" --seconds "$SECONDS_ARG" \
	--topic /cmd_vel_mux --no-mode