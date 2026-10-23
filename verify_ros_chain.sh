#!/usr/bin/env bash
# 端到端验证底盘链路：cmd_vel -> 下行目标 -> 固件实际轮速 -> /odom
#
# 做法：起一个 chassis_driver，再用 chassis_ros_check.py 发 cmd_vel 并按时间窗取中位数
# 汇总，最后打出达标判定。不用 `ros2 topic echo | grep`——它的采样时刻不受控，
# 会让「目标」读到 0、让 /odom 读到上一时刻的值，结果无法重复。
#
# 轮子请架空（车垫砖上）。用法:
#   ./verify_ros_chain.sh                          # 直行 0.3 m/s
#   ./verify_ros_chain.sh --linear 0 --angular 3.5 # 原地左转（单轮约 198mm/s）
#   ./verify_ros_chain.sh --linear -0.2            # 倒退
#
# 注意：不要加 set -u —— ROS 的 setup.bash 会引用未定义的 AMENT_* 变量而报错
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$WS_DIR"
CHECKER="${WS_DIR}/chassis_ros_check.py"
if [ ! -f "$CHECKER" ]; then
  echo "错误：缺少 ${CHECKER}；请先提供底盘链路检查程序。" >&2
  exit 2
fi
source /opt/ros/humble/setup.bash
source "${WS_DIR}/install/setup.bash"

NODE_PID=""
cleanup() {
  [ -n "$NODE_PID" ] && kill "$NODE_PID" 2>/dev/null
  wait 2>/dev/null
}
trap cleanup EXIT

# 先清掉上一次可能残留的底盘节点：它们会各自打开同一个 tty，上行字节被多个进程瓜分
# （每个都半死不活，link_alive 乱跳），下行序号互相穿插会被固件当旧命令丢弃。
pkill -f "${WS_DIR}/install/cerberus_chassis/lib/cerberus_chassis/chassis_driver" 2>/dev/null
sleep 1.0

# 坑：不要用 `ros2 run` 启动 —— ros2 run 自己是个壳进程，kill 壳进程会把真正的节点
# 留成孤儿，继续占着串口。直接启动安装目录里的可执行文件，拿到的 PID 就是节点本身。
DRIVER_BIN="${WS_DIR}/install/cerberus_chassis/lib/cerberus_chassis/chassis_driver"
"${DRIVER_BIN}" >/tmp/chassis_drv.log 2>&1 &
NODE_PID=$!
sleep 2.5

python3 "$CHECKER" "$@"
RC=$?

echo
echo "=== 驱动节点日志（尖峰丢弃 / 告警）==="
grep -aE "尖峰|WARN|ERROR|撤销" /tmp/chassis_drv.log | tail -8 || echo "(无告警)"
exit "$RC"
