#!/usr/bin/env bash
# 场景录制：一条命令把一次实验的所有相关话题录成一个 bag。
#
# 为什么要脚本而不是手敲 ros2 bag record：
#   1. 话题清单容易漏（漏了 /semantic_obstacles 就没法算最小间距，
#      漏了 /cmd_vel 就算不出急刹）；
#   2. 每次实验必须带场景标签，否则 20 个 bag 放在一起没人分得清
#      哪次是椭圆、哪次是圆盘；
#   3. 指标要用 metrics.py 离线算，话题与目录结构必须固定。
#
# 用法：
#   bash TOOLS/stack/record_run.sh <场景名> [--baseline] [--seconds 60] [--with-images]
#
# 例：
#   # 走廊场景，椭圆（默认）
#   bash TOOLS/stack/record_run.sh corridor_narrow
#   # 同一场景的圆盘基线（会同时把 semantic 的椭圆临时关掉，见 --baseline）
#   bash TOOLS/stack/record_run.sh corridor_narrow_baseline --baseline
#   # 固定时长 90s，然后自动停止
#   bash TOOLS/stack/record_run.sh crossing --seconds 90
#
# 产出：
#   runs/<场景名>_<时间戳>/
#       ├── metadata.yaml + *.db3    （rosbag2）
#       └── run.json                 （参数快照：椭圆是否开、关键阈值）
#
# 录完直接跑：
#   python3 TOOLS/check/metrics.py runs/<目录>

# 只开 pipefail，不开 -u：ROS 的 setup.bash 里有 AMENT_TRACE_SETUP_FILES
# 这类“可能未定义”的变量，set -u 会让 source 直接报 unbound variable 并退出。
set -o pipefail

cd "$(dirname "$0")/.." || exit 1
# ROS 的 setup 脚本与 set -u 不兼容，source 期间临时关掉，完了再打开
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [ -f install/setup.bash ]; then
  # shellcheck disable=SC1091
  source install/setup.bash
fi
set -u

SCENARIO="${1:-}"
if [ -z "$SCENARIO" ]; then
  echo "用法: bash TOOLS/stack/record_run.sh <场景名> [--baseline] [--seconds N] [--with-images]" >&2
  exit 2
fi
shift || true

BASELINE=0
SECONDS_LIMIT=0
WITH_IMAGES=0
FORCE=0
while [ $# -gt 0 ]; do
  case "$1" in
    --baseline) BASELINE=1 ;;
    --seconds) shift; SECONDS_LIMIT="${1:-0}" ;;
    --with-images) WITH_IMAGES=1 ;;
    --force) FORCE=1 ;;
    *) echo "未知参数: $1" >&2; exit 2 ;;
  esac
  shift || true
done

STAMP=$(date +%Y%m%d_%H%M%S)
OUT="runs/${SCENARIO}_${STAMP}"
# 不要预先 mkdir：rosbag2 record -o 要求目标目录不存在，
# 目录由它自己创建（先建好会报 “path already exists” 直接退出）。
# 参数快照因此写成函数，录完再落到 bag 目录里。
write_meta() {
  cat > "$OUT/run.json" <<EOF
{
  "scenario": "$SCENARIO",
  "baseline": $([ "$BASELINE" = "1" ] && echo true || echo false),
  "ellipse_enabled": "$ELLIPSE",
  "started_at": "$(date -Iseconds)",
  "hostname": "$(hostname)",
  "ros_domain_id": "${ROS_DOMAIN_ID:-0}"
}
EOF
}

# 核心话题：缺一个都会让指标算不出来
TOPICS=(
  /scan
  /odom
  /cmd_vel              # Nav2 / velocity_smoother 输出
  /cmd_vel_mux          # mode_manager 仲裁后的最终速度（是它驱动底盘）
  /cmd_vel_follow       # 跟随节点直连模式
  /cmd_vel_teleop       # 远程人工控制
  /cerberus/detections  # YOLO 原始检测
  /cerberus/tracks      # ByteTrack（算 ID switch）
  /semantic_obstacles   # 动态+静态足迹（算最小间距）
  /semantic_obstacles_static
  /cerberus/mode/state
  /cerberus/task/status
  /diagnostics
  /tf
  /tf_static
)
if [ "$WITH_IMAGES" = "1" ]; then
  TOPICS+=(/camera/color/image_raw /camera/depth/image_raw)
fi

# 基线对照：圆盘基线的定义是「同一个节点、同一个跟踪链路，只关椭圆」。
# 用 sp_param.py 现场改（rclpy 直连 DDS，不经 daemon），
# 避免出现「基线是另一份代码」这种不可比的情况。
if [ "$BASELINE" = "1" ]; then
  echo "[baseline] 关闭时变椭圆（退化回固定圆盘）"
  if python3 TOOLS/check/sp_param.py set ellipse_enabled false --timeout 15 >/dev/null 2>&1; then
    # 回读确认：set 返回成功不代表值真的生效
    CLOSED=$(python3 TOOLS/check/sp_param.py get ellipse_enabled --timeout 15 2>/dev/null \
      | awk '/value is:/{print $NF}')
    case "$CLOSED" in
      False|false) echo "[baseline] 已关闭并回读确认" ;;
      *)
        echo "[baseline][错误] 关闭后回读=$CLOSED，这一组记不成 baseline，已中止。" >&2
        python3 TOOLS/check/sp_param.py set ellipse_enabled true --timeout 15 >/dev/null 2>&1
        exit 2
        ;;
    esac
  else
    echo "[baseline] 警告：/semantic_projection 不在线，椭圆未关闭" >&2
  fi
  ELLIPSE=false
else
  # 走 rclpy 直连：本机 ros2 daemon 挂在时 `ros2 param get` 要 46s 才超时，
  # 而 rclpy 不受影响。仍保留重试，覆盖节点刚启动、服务还没起来的瞬间。
  ELLIPSE=
  for _ in 1 2 3; do
    ELLIPSE=$(python3 TOOLS/check/sp_param.py get ellipse_enabled --timeout 15 2>/dev/null \
      | awk '/value is:/{print $NF}')
    [ -n "$ELLIPSE" ] && break
    sleep 1
  done
  ELLIPSE=${ELLIPSE:-unknown}
  # 踩过的坑：上一组 baseline 把椭圆关了、没复位，下一组“Ours”实际录成了圆盘。
  # 事后从 bag 里看不出来，只能靠这里拦住。
  case "$ELLIPSE" in
    True|true) ;;
    *)
      # 这里必须是硬失败而不是警告：录出来的东西事后从 bag 里看不出来，
      # 90 秒白跑还以为拿到了 Ours 数据。
      if [ "$FORCE" = "1" ]; then
        echo "[警告] ellipse_enabled=$ELLIPSE，但指定了 --force，继续录（这一组不能当 Ours 用）" >&2
      else
        echo "[错误] 当前 ellipse_enabled=$ELLIPSE，这一组会录成固定圆盘，与 Ours 不可比，已中止。" >&2
        echo "       先执行：python3 TOOLS/check/sp_param.py set ellipse_enabled true" >&2
        echo "       确需强行录制请加 --force" >&2
        exit 2
      fi
      ;;
  esac
fi

# 录完把椭圆恢复，避免影响下一组
restore_params() {
  if [ "$BASELINE" = "1" ]; then
    python3 TOOLS/check/sp_param.py set ellipse_enabled true --timeout 15 >/dev/null 2>&1 \
      && echo "[baseline] 已恢复 ellipse_enabled=true"
  fi
}

# 踩过的坑：预检不过时脚本 exit 3，restore_params 永远不会被调到，
# 椭圆就一直停在 false，下一组 Ours 默默变成圆盘。所以用 trap 兜住所有退出路径。
trap restore_params EXIT INT TERM

# 录前预检：没有人 / 定位没起来 / 车根本不会动时直接中止。
# 不做这一步的代价是录出 90 秒静止风景（dist_total=0），两组数据全废。
if [ "$FORCE" != "1" ]; then
  case "$SCENARIO" in
    crossing*|patrol*|nav*)
      PRE_ARGS=(--no-person-required) ;;
    *)
      PRE_ARGS=() ;;
  esac
  if ! python3 TOOLS/check/preflight.py "${PRE_ARGS[@]}"; then
    echo "\n预检不通过，未开始录制。确认环境后重试，或加 --force 跳过。" >&2
    exit 3
  fi
fi

# 参数快照：写进 run.json，事后能证明这次跑的是哪套配置（录完再写）

echo "录制 -> $OUT"
echo "话题: ${TOPICS[*]}"

RECORD_ARGS=(record -o "$OUT" --storage sqlite3)
for t in "${TOPICS[@]}"; do
  RECORD_ARGS+=("$t")
done

if [ "$SECONDS_LIMIT" -gt 0 ] 2>/dev/null; then
  # setsid：让 ros2 bag 和它 fork 出来的子进程进入**独立进程组**。
  # 踩过的坑：ros2 bag record 自己只是壳，真正写 db3 的是子进程；
  # 只给外层 PID（或用 timeout 只发子进程）发 SIGINT 时，写盘的那层收不到，
  # 表现为「到点了进程不退、runs/ 迟迟不出现、Ctrl-C 也杀不掉」。
  # 唯一可靠的办法是对整个进程组发信号。
  setsid ros2 bag "${RECORD_ARGS[@]}" &
  BAG_PID=$!

  # 3 秒内没建出目录，基本可以断定没真正开始录（话题名写错/磁盘满/权限）
  sleep 3
  if [ ! -d "$OUT" ]; then
    echo "[录包][WARN] 3s 内没有创建 $OUT，录制可能没启动。" >&2
    echo "  检查 ros2 bag record 那一行有没有报错；磁盘：df -h ." >&2
  fi

  sleep "${SECONDS_LIMIT}"
  kill -INT -- "-${BAG_PID}" 2>/dev/null || kill -INT "$BAG_PID" 2>/dev/null
  # 最多给 10s 写完 metadata，超时强杀（强杀会丢 metadata，bag 需要 repair）
  for _ in $(seq 1 10); do
    kill -0 "$BAG_PID" 2>/dev/null || break
    sleep 1
  done
  if kill -0 "$BAG_PID" 2>/dev/null; then
    echo "[录包] 10s 内未退出，强制结束（缓存可能未落盘）" >&2
    kill -KILL -- "-${BAG_PID}" 2>/dev/null
  fi
  wait "$BAG_PID" 2>/dev/null
  [ -d "$OUT" ] && write_meta
  restore_params
  exit 0
fi

echo "按 Ctrl-C 结束录制（会自动写完 metadata）"
ros2 bag "${RECORD_ARGS[@]}"
[ -d "$OUT" ] && write_meta
restore_params
