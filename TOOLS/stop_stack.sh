#!/usr/bin/env bash
# 优雅停止整套 ROS 栈（含被 launch 遗弃的孤儿子进程）。
#
# 为什么不用 pkill -f 写在一行里：模式串会命中执行它的那条 ssh/bash 命令行，
# 把自己也杀掉，表现为「命令无输出 + exit 1」。所以模式串只写在脚本文件里。
#
# 为什么必须先 TERM 不能 KILL：chassis_driver 需要在退出时 close() 串口并
# 保存下行序号；直接 KILL 会让 STM32 侧停在“接受帧但不驱动电机”的状态，
# 之后只有给底盘断电重启才能恢复。
set -o pipefail

TERM_WAIT=8

echo "== 1) 停止 launch 主进程（阻止 respawn）=="
# 踩过的坑：system.launch.py 带 respawn，先 TERM 子节点会被立刻重启一遍，
# 永远杀不完；必须先让 launch 主进程退出，再清理它留下的子节点。
if pgrep -f 'bin/ros2[ ]launch' >/dev/null 2>&1; then
	pkill -TERM -f 'bin/ros2[ ]launch' 2>/dev/null
	sleep 3
	echo "   launch 主进程已停止"
else
	echo "   没有 launch 在运行（可能是孤儿节点）"
fi

echo "== 2) TERM 节点 =="
pkill -TERM -f '/opt/ros/humble/lib/' 2>/dev/null
pkill -TERM -f 'ros2_ws/install/' 2>/dev/null
sleep "$TERM_WAIT"

echo "== 3) 检查残留 =="
LEFT=$(pgrep -f '/opt/ros/humble/lib/|ros2_ws/install/' 2>/dev/null | grep -vx "$$" | wc -l)
if [ "$LEFT" -gt 0 ]; then
	echo "仍有 $LEFT 个进程，再等一轮"
	sleep 5
	LEFT=$(pgrep -f '/opt/ros/humble/lib/|ros2_ws/install/' 2>/dev/null | grep -vx "$$" | wc -l)
fi
if [ "$LEFT" -gt 0 ]; then
	echo "仍未退出（$LEFT 个），强制结束："
	pgrep -af '/opt/ros/humble/lib/|ros2_ws/install/' | grep -vx "$$" | head -10
	pkill -KILL -f '/opt/ros/humble/lib/' 2>/dev/null
	pkill -KILL -f 'ros2_ws/install/' 2>/dev/null
	sleep 2
fi

echo "== ros2 daemon =="
ros2 daemon stop >/dev/null 2>&1 || true

echo -n "nodes : "
timeout 10 ros2 node list 2>/dev/null | wc -l
echo -n "串口占用 : "
fuser /dev/ttyAMA2 2>/dev/null || echo 空闲