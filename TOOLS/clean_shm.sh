#!/usr/bin/env bash
# 清理 /dev/shm 里的 FastDDS 孤儿共享内存段。
#
# 背景
# ----
# FastDDS 每个 DomainParticipant 会在 /dev/shm 建一组文件：
#   fastrtps_<guid>        数据段（mmap）
#   fastrtps_<guid>_el     事件段（mmap）
#   fastrtps_port<NNN>     端口/租约文件（可能只 open 不 mmap）
#   fastrtps_port<NNN>_el
# 正常退出时 DDS 自己删；但被 SIGKILL / 段错误 / OOM 杀时就会残留成孤儿。
# 板子实测：一次崩溃累积 8~60 个无主段。
#
# 为什么只删"无进程使用"的
# ------------------------
# cerberus-panel / cerberus-probe 是独立 systemd 单元，可能比整机栈先起，
# 并且持有自己的 fastrtps 段。无条件 rm -rf 会把它们正在用的段抽走，
# DDS 通信立刻断（网页面板收不到任何状态）。
#
# 判活必须同时查两处，只查一处会漏：
#   1. /proc/*/maps  —— mmap 映射的数据段（数据段一定是 mmap 的）
#   2. /proc/*/fd    —— open() 但未 mmap 的端口文件
# 只查 maps 会把所有 fastrtps_port* 误判成孤儿（实测 60 个全被误判）。
#
# 用法
# ----
#   TOOLS/clean_shm.sh            # 只删孤儿段
#   TOOLS/clean_shm.sh --dry-run  # 只列出来，不删
#   TOOLS/clean_shm.sh --all      # 全删（危险：需先停掉所有 ROS 进程）
#
# 退出码恒为 0：它被 systemd 的 ExecStartPre 调用，非 0 会阻止整机栈启动。

set -uo pipefail

DRY_RUN=0
DELETE_ALL=0
for arg in "$@"; do
  case "$arg" in
    --dry-run) DRY_RUN=1 ;;
    --all)     DELETE_ALL=1 ;;
    -h|--help) sed -n '2,32p' "${BASH_SOURCE[0]}"; exit 0 ;;
  esac
done

SHM_DIR=/dev/shm
[[ -d "$SHM_DIR" ]] || exit 0

shopt -s nullglob
files=("$SHM_DIR"/fastrtps_*)
shopt -u nullglob
if (( ${#files[@]} == 0 )); then
  echo "clean_shm: /dev/shm 里没有 fastrtps 段"
  exit 0
fi

# ---- 建立"正在使用"的段名集合 ----
declare -A held=()

# ① mmap 映射
while IFS= read -r line; do
  path=${line##* }
  [[ "$path" == /dev/shm/fastrtps_* ]] && held["$path"]=1
done < <(cat /proc/[0-9]*/maps 2>/dev/null)

# ② 打开的文件描述符
while IFS= read -r path; do
  [[ "$path" == /dev/shm/fastrtps_* ]] && held["$path"]=1
done < <(ls -l /proc/[0-9]*/fd/* 2>/dev/null | sed -n 's#.*-> \(/dev/shm/fastrtps_.*\)$#\1#p' | sort -u)

removed=0
removed_bytes=0
kept=0
orphans=()

for f in "${files[@]}"; do
  if (( DELETE_ALL == 0 )) && [[ -n "${held[$f]:-}" ]]; then
    kept=$((kept + 1))
    continue
  fi
  orphans+=("$f")
done

for f in "${orphans[@]}"; do
  size=$(stat -c%s "$f" 2>/dev/null || echo 0)
  if (( DRY_RUN )); then
    echo "would remove: $f (${size}B)"
  else
    rm -f -- "$f" 2>/dev/null
  fi
  removed=$((removed + 1))
  removed_bytes=$((removed_bytes + size))
done

total=${#files[@]}
if (( DRY_RUN )); then
  echo "clean_shm: [dry-run] 可删 $removed 个 / 共 $total 个, 在用 $kept 个"
else
  echo "clean_shm: 删除孤儿段 $removed 个 (${removed_bytes}B), 保留在用段 $kept 个 (共 $total)"
fi

exit 0
