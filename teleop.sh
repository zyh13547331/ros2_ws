#!/usr/bin/env bash
# 键盘遥控遥操作（速度参数已按本车标定值配好）
#
# 为什么不能直接用 teleop_twist_keyboard 的默认值：
#   它默认 speed=0.5 m/s、turn=1.0 rad/s，而本车（car_v3）track_mm=324：
#     * 原地转：单轮目标 = turn * track_mm / 2 = 1.0 * 324 / 2 = 162 mm/s，
#       这个速度基本落在电机死区里 → 按 j/l 几乎不动，表现为「转不了弯」
#     * 边走边转：外轮要 0.5*1000 + 100 = 600 mm/s，超过固件 ±500 的限幅被砍掉，
#       左右轮被削成一样快 → 转向半径失真、基本转不过来
#
# 本脚本按 track_mm 反算 turn，让原地转的单轮速度落在可用区间（约 120~250mm/s）：
#     turn = 2 * WHEEL_TURN / track_mm
# 线速度取 0.25 m/s（=250mm/s），给差速留出余量，不会撞到 500 的限幅。
#
# 【R5/CF-4 2026-12-27】WHEEL_TURN 已按实测死区与固件 pivot 缩放校正：
#   实测轮速死区 ≈ 110 mm/s；固件 chassis.h 有 CHASSIS_PIVOT_SCALE=50
#   （左右目标符号相反时各乘 50%），故 WHEEL_TURN 必须 > 220 才能让实际单轮超过死区。
#   取 240 -> 实际单轮 120 mm/s。
#
# 用法:  ./teleop.sh             （默认原地转单轮 200mm/s）
#        WHEEL_TURN=250 ./teleop.sh
#        WHEEL_TURN=200 LINEAR=0.25 ./teleop.sh
set -e

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

TRACK_MM=${TRACK_MM:-324}      # 必须与 cerberus_chassis/config/params.yaml 的 track_mm 一致
LINEAR=${LINEAR:-0.25}         # 直行线速度 m/s（固件单轮上限 500mm/s）
WHEEL_TURN=${WHEEL_TURN:-240}  # 原地转单轮目标 mm/s；经 pivot 缩50% 后实际 120 > 死区110

TURN=$(python3 -c "print(round(2*${WHEEL_TURN}/${TRACK_MM}, 2))")
STRAIGHT_MM=$(python3 -c "print(int(${LINEAR}*1000))")

echo "track_mm=${TRACK_MM}  linear=${LINEAR} m/s  turn=${TURN} rad/s"
echo "  直行时单轮速度 ≈ ${STRAIGHT_MM} mm/s（固件上限 500）"
echo "  原地转时单轮速度 ≈ ${WHEEL_TURN} mm/s（pivot 缩50% 后实际 $((WHEEL_TURN/2)) mm/s）"
echo "  原地转左右目标 = ${WHEEL_TURN} 与 -${WHEEL_TURN}（互为反向，靠固件反向保护之外的能力）"
echo
echo "按键：i 前进  , 后退  j 左转  l 右转  k 停  u/o/m/. 边走边转"
echo "      q/z 加减线速度   w/x 加减角速度"
echo

source /opt/ros/humble/setup.bash
source "${WS_DIR}/install/setup.bash"
exec ros2 run teleop_twist_keyboard teleop_twist_keyboard \
    --ros-args -p speed:="${LINEAR}" -p turn:="${TURN}"
