#!/usr/bin/env bash
# Cerberus 日志轮转（自实现，不依赖 logrotate 包）
#
# 为什么不用 logrotate
# -------------------
# RDK X5 的 Ubuntu 22.04 镜像里 logrotate 没预装，也没有 logrotate.timer。
# 装 apt 包需要联网 + 引入一堆依赖，而我们要做的逻辑只有"超过阈值就截断、
# 保留 N 份"，20 行 shell 就够，还能精确处理 systemd append: 的特殊情况。
#
# 关键：systemd 的 append: 会一直持有文件 fd 不 reopen
# ---------------------------------------------------
# 所以不能 mv 走后新建文件 —— systemd 会继续写被 mv 掉的旧 inode，
# 新文件永远是空的（现场表现："轮转后日志就停了"）。
# 必须用 `: > file`（原地截断，保持同一 inode）或 `cat x > f && : > x`。
# 本脚本采用「cp 到归档 → 原地截断」，与 logrotate 的 copytruncate 等价。
#
# 阈值
# ----
#   MAX_SIZE_MB=50   单文件超过 50MB 就轮转
#   KEEP=3           保留 3 份压缩归档
#   归档命名 stack.log.20261211-201530.gz
#   目前实测增长 19MB/天 → 约 2.5 天轮转一次，长期占用 ≤ 200MB

set -uo pipefail

LOG_DIR=${LOG_DIR:-/var/log/cerberus}
MAX_SIZE_MB=${MAX_SIZE_MB:-50}
KEEP=${KEEP:-3}
MAX_BYTES=$((MAX_SIZE_MB * 1024 * 1024))

rotate_one() {
  local f="$1"
  [[ -f "$f" ]] || return 0

  local size
  size=$(stat -c%s "$f" 2>/dev/null || echo 0)
  if (( size < MAX_BYTES )); then
    return 0
  fi

  local ts
  ts=$(date +%Y%m%d-%H%M%S)
  local arc="${f}.${ts}"

  # cp 而不是 mv：保持原 inode 不变，systemd 的 fd 继续有效
  if ! cp -p -- "$f" "$arc" 2>/dev/null; then
    echo "rotate: cp 失败，跳过 $f" >&2
    return 0
  fi
  # 原地截断
  if ! : > "$f" 2>/dev/null; then
    echo "rotate: 截断失败，回滚 $f" >&2
    rm -f -- "$arc"
    return 0
  fi

  # 压缩（gzip 不在时保留裸文件，不报错）
  if command -v gzip >/dev/null 2>&1; then
    gzip -f -- "$arc" 2>/dev/null || true
  fi

  echo "rotated: $f (${size}B) -> ${arc}.gz"
}

# ---- 主日志 ----
for name in stack.log panel.log probe.log foxglove.log; do
  rotate_one "$LOG_DIR/$name"
done

# ---- ROS per-run 日志目录 ----
# 每个 /var/log/cerberus/ros/<timestamp>/ 是一次运行的全部节点日志。
# 只做「按目录数量清理」：保留最近 10 个运行目录，更早的整体删掉。
# 这比逐文件轮转更有效，因为一次运行会产生几十个小文件。
ROS_LOG_DIR="$LOG_DIR/ros"
if [[ -d "$ROS_LOG_DIR" ]]; then
  # 按修改时间倒序，跳过前 10 个，其余删除
  mapfile -t dirs < <(find "$ROS_LOG_DIR" -mindepth 1 -maxdepth 1 -type d \
                        -printf '%T@ %p\n' 2>/dev/null | sort -rn | awk 'NR>10 {print $2}')
  for d in "${dirs[@]:-}"; do
    [[ -n "$d" && -d "$d" ]] || continue
    rm -rf -- "$d" 2>/dev/null && echo "removed old ros log dir: $d"
  done
fi

# ---- 清理超出 KEEP 的归档 ----
for prefix in stack.log panel.log probe.log foxglove.log; do
  mapfile -t arcs < <(find "$LOG_DIR" -maxdepth 1 -name "${prefix}.*" \
                        \( -name '*.gz' -o -name '*.[0-9]*' \) \
                        -printf '%T@ %p\n' 2>/dev/null | sort -rn | awk -v k="$KEEP" 'NR>k {print $2}')
  for a in "${arcs[@]:-}"; do
    [[ -n "$a" && -f "$a" ]] || continue
    rm -f -- "$a" 2>/dev/null && echo "removed old archive: $a"
  done
done

exit 0