#!/usr/bin/env bash
# 安装 cerberus udev 规则并验证符号链接
# 用法: sudo bash TOOLS/migrate_x5/install_udev.sh
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RULES="$HERE/99-cerberus.rules"

if ! grep -qE 'KERNEL=="ttyS[0-9]+"' "$RULES"; then
  echo "!! 规则里没有 ttyS 条目"; exit 1
fi

TTY=$(grep -oE 'ttyS[0-9]+' "$RULES" | head -1)
if ! stty -F "/dev/$TTY" 115200 2>/dev/null; then
  echo "!! /dev/$TTY 打不开（X5 上只有 ttyS1 / ttyS5 可用）"
  if stty -F /dev/ttyS5 115200 2>/dev/null; then
    read -r -p "   /dev/ttyS5 可打开，改用它吗？(y/N) " ans
    if [[ "$ans" == "y" ]]; then
      sed -i 's/KERNEL=="ttyS[0-9]*"/KERNEL=="ttyS5"/' "$RULES"
      TTY=ttyS5
    else
      exit 1
    fi
  else
    exit 1
  fi
fi
echo "OK: /dev/$TTY 可打开（115200）"

install -m 0644 "$RULES" /etc/udev/rules.d/99-cerberus.rules
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty
sleep 1

echo "== 验证 =="
for d in /dev/cerberus_chassis /dev/cerberus_lidar; do
  if [[ -L "$d" ]]; then echo "OK   $d -> $(readlink -f "$d")"; else echo "MISS $d（雷达未插？）"; fi
done

if [[ ! -L /dev/cerberus_chassis ]]; then
  echo "!! 底盘符号链接缺失，检查 ttyS 编号是否与规则一致"; exit 1
fi

echo
echo "下一步: 把 params.yaml / chassis_driver.py / chassis_driver.launch.py 里的"
echo "        /dev/ttyS1 改成 /dev/cerberus_chassis，"
echo "        X4.yaml 的 port 改成 /dev/cerberus_lidar"
