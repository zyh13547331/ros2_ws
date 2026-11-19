#!/usr/bin/env bash
# 视觉语义链路一次性自检（跟踪 + 椭圆 + 静态足迹 + DWB 参数）。
#
# 用法（先起 bringup 或 depth_semantic.launch.py，再另开终端跑）：
#   cd ~/ros2_ws
#   bash TOOLS/verify_semantic.sh
#
# 只读检查，不改任何运行状态。

cd "$(dirname "$0")/.." || exit 1
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
source install/setup.bash

pass=0
fail=0
ok()  { echo "  [OK]   $1"; pass=$((pass + 1)); }
bad() { echo "  [FAIL] $1"; fail=$((fail + 1)); }

hz_of() {
  timeout 6 ros2 topic hz "$1" --window 8 2>/dev/null \
    | awk '/average rate/{print $3; exit}'
}

echo "== 1. 进程"
for name in astra_camera vision_node semantic_projection byte_tracker; do
  count=$(pgrep -cf "$name" 2>/dev/null || echo 0)
  if [ "${count:-0}" -ge 1 ]; then ok "$name"; else bad "$name 未运行"; fi
done

echo "== 2. 话题频率"
check_hz() {
  value=$(hz_of "$1")
  if [ -z "$value" ]; then
    bad "$1 无数据"
    return
  fi
  if awk -v v="$value" -v lo="$2" 'BEGIN{exit !(v >= lo)}'; then
    ok "$1 = ${value} Hz (>= $2)"
  else
    bad "$1 = ${value} Hz (< $2)"
  fi
}
check_hz /camera/color/image_raw 20
check_hz /cerberus/tracks 6
check_hz /semantic_obstacles 2

echo "== 3. 点云稳定性（10 次采样，检测保持是否生效）"
widths=""
zeros=0
nonzeros=0
for _ in $(seq 10); do
  w=$(timeout 2 ros2 topic echo /semantic_obstacles --field width --once \
        2>/dev/null | head -n 1)
  widths="$widths ${w:-NA}"
  case "$w" in
    0) zeros=$((zeros + 1)) ;;
    NA|'') ;;
    *) nonzeros=$((nonzeros + 1)) ;;
  esac
  sleep 0.2
done
echo "  widths:$widths"
if [ "$zeros" -gt 0 ] && [ "$nonzeros" -gt 0 ]; then
  bad "点云在 0 / 非 0 之间跳 -> detection_hold 没生效或 YOLO 抖得厉害"
else
  ok "点云稳定（0 或非 0 之一，未来回跳）"
fi

echo "== 4. 关键参数"
show_param() {
  node=$1
  name=$2
  want=$3
  value=$(timeout 3 ros2 param get "$node" "$name" 2>/dev/null \
            | sed 's/.*: //' | tr -d "'")
  if [ -z "$value" ]; then
    echo "  $name = <读不到，节点没起?>"
    return
  fi
  if [ -z "$want" ] || [ "$value" = "$want" ]; then
    ok "$name = $value"
  else
    bad "$name = $value（期望 $want）"
  fi
}
show_param /semantic_projection margin_static 0.18
show_param /semantic_projection detection_hold 0.4
show_param /semantic_projection ellipse_enabled true
show_param /byte_tracker frame_rate 12.0
show_param /controller_server FollowPath.sim_time 1.6
show_param /controller_server FollowPath.linear_granularity 0.06
show_param /controller_server FollowPath.BaseObstacle.scale 0.12

echo
echo "== 结果：通过 $pass 项，失败 $fail 项"
if [ "$fail" -gt 0 ]; then
  echo "有失败项时先看对应节点的启动终端输出。"
fi
exit 0
