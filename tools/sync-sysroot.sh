#!/bin/bash
# 从板子增量同步交叉编译用的 sysroot
#
# 为什么是"增量"：sysroot 里的 ROS 库和系统库会随板子升级而变，
# 全量重拷要 10 分钟（2.76GB，含大量交叉编译用不到的 .a 与 LLVM/webkit）。
# 这里只同步真正需要的部分，并跳过已经一致的文件。
#
# 用法：./sync-sysroot.sh [板子地址]
#   缺省取 $BOARD_HOST / tools/board.env / ~/.config/cerberus/board.env
#
# 注意：本脚本必须在 WSL 里跑，且 WSL 到板子的 ssh 要通。
# 若 WSL 走 Tailscale DERP 很慢，请改用 Windows 侧的 fetch 流程（见 README）。
set -euo pipefail

# 工程根目录由脚本自身位置反推（本脚本在 <root>/tools/ 下）
TOOLS_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
ROOT_DIR="$(cd "$TOOLS_DIR/.." && pwd)"

# 板子地址：命令行参数 > 环境变量 > 配置文件
if [ -n "${1:-}" ]; then
  BOARD="$1"
else
  if [ -z "${BOARD_HOST:-}" ]; then
    for _c in "$ROOT_DIR/tools/board.env" \
              "${XDG_CONFIG_HOME:-$HOME/.config}/cerberus/board.env"; do
      if [ -f "$_c" ]; then
        # shellcheck disable=SC1090
        . "$_c"
        [ -n "${BOARD_HOST:-}" ] && break
      fi
    done
  fi
  BOARD="${BOARD_HOST:-root@100.103.205.8}"
fi

SYSROOT="$ROOT_DIR/sysroot"
STAGE=/tmp/sysroot-stage
SSH="ssh -o StrictHostKeyChecking=no -o ServerAliveInterval=5 -o ServerAliveCountMax=6"

echo "==> 板子: $BOARD"
echo "==> sysroot: $SYSROOT"

mkdir -p "$SYSROOT" "$STAGE"

echo "==> 1/4 系统头文件（约 47MB）"
rsync -az --delete --info=progress2 \
  -e "$SSH" "$BOARD:/usr/include/" "$SYSROOT/usr/include/"
# aarch64 专属头文件在 /usr/include/aarch64-linux-gnu，已被上面覆盖

echo "==> 2/4 必需的运行时库与启动文件"
LIBDIR=/usr/lib/aarch64-linux-gnu
mkdir -p "$SYSROOT/usr/lib/aarch64-linux-gnu"
NEEDED_LIBS="libc.so.6 libm.so.6 libssl.so.3 libcrypto.so.3 libmosquitto.so libstdc++.so.6 libgcc_s.so.1 libspdlog.so.1 libfmt.so.8 libconsole_bridge.so.1.0 liborocos-kdl.so.1.5 libpython3.10.so.1.0"
NEEDED_CRT="crt1.o crti.o crtn.o Scrt1.o rcrt1.o libc_nonshared.a ld-linux-aarch64.so.1"
for f in $NEEDED_LIBS $NEEDED_CRT; do
  rsync -az -e "$SSH" "$BOARD:$LIBDIR/$f" "$SYSROOT/usr/lib/aarch64-linux-gnu/" 2>/dev/null || \
    echo "    跳过（板子上没有）: $f"
done
# 补符号链接与 .so 开发链接
for n in libssl.so libcrypto.so libmosquitto.so libstdc++.so libspdlog.so libfmt.so \
         libconsole_bridge.so liborocos-kdl.so libpython3.10.so; do
  rsync -az -e "$SSH" "$BOARD:$LIBDIR/$n" "$SYSROOT/usr/lib/aarch64-linux-gnu/" 2>/dev/null || true
done

echo "==> 3/4 ROS Humble（约 62MB 压缩）"
rsync -az --delete --exclude='*.bag' --exclude='*/test/*' --exclude='*/.git/*' \
  --info=progress2 -e "$SSH" \
  "$BOARD:/opt/ros/humble/" "$SYSROOT/opt/ros/humble/"

echo "==> 4/4 cerberus_msgs（必须解引用软链）"
rm -rf "$SYSROOT/root/ros2_ws/install/cerberus_msgs"
$SSH "$BOARD" "tar czhf - -C /root/ros2_ws install/cerberus_msgs" | \
  tar xzf - -C "$SYSROOT/root/ros2_ws/"

# ---- 修补 ROS 导出文件里的板子绝对路径 ----
# ROS 在板子上编译时把 /usr/lib/aarch64-linux-gnu/libpython3.10.so 这类
# 绝对路径写死进了 *Export.cmake，交叉链接时会去找主机上不存在的路径。
echo "==> 修补 ROS 导出文件中的绝对路径"
python3 "$TOOLS_DIR/fix-abs-paths.py" "$SYSROOT"

# libc.so 是链接脚本，含 /lib/... 绝对路径，改写成 sysroot 相对
cat > "$SYSROOT/usr/lib/aarch64-linux-gnu/libc.so" <<'EOF'
OUTPUT_FORMAT(elf64-littleaarch64)
GROUP ( /usr/lib/aarch64-linux-gnu/libc.so.6 /usr/lib/aarch64-linux-gnu/libc_nonshared.a  AS_NEEDED ( /usr/lib/aarch64-linux-gnu/ld-linux-aarch64.so.1 ) )
EOF

# /lib -> usr/lib（libc.so 脚本里引用 /lib/... 时会走这条）
ln -sfn usr/lib "$SYSROOT/lib"

echo
echo "==> 完成：$SYSROOT"
du -sh "$SYSROOT"