#!/usr/bin/env bash
# 安装/卸载开机自启与看门狗（需要 sudo）
#
# ⚠️ 已过时（Orange Pi 时代）：这套单元起的是 start_all.sh 里的演示链路
# （自带 broker + 雷达 + 相机 + 假底盘），会与迁移后的 cerberus-stack.service 抢串口/话题。
# X5 上请改用： sudo bash TOOLS/migrate_x5/install_autostart.sh
#
#   sudo bash TOOLS/web/install_services.sh            # 安装并立即启动
#   sudo bash TOOLS/web/install_services.sh --uninstall
#   systemctl status cerberus-web cerberus-ensure.timer
#   journalctl -u cerberus-web -f
set +e
[ "$(id -u)" = "0" ] || { echo "请用 sudo 运行"; exit 1; }

SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/systemd"
DST=/etc/systemd/system

if [ "${1:-}" = "--uninstall" ]; then
  systemctl disable --now cerberus-ensure.timer
  systemctl disable --now cerberus-web.service
  rm -f "$DST/cerberus-web.service" "$DST/cerberus-ensure.service" "$DST/cerberus-ensure.timer"
  systemctl daemon-reload
  echo "已卸载（进程可能还在跑，用 TOOLS/web/stop_all.sh 清掉）"
  exit 0
fi

install -m 644 "$SRC/cerberus-web.service"     "$DST/cerberus-web.service"
install -m 644 "$SRC/cerberus-ensure.service"  "$DST/cerberus-ensure.service"
install -m 644 "$SRC/cerberus-ensure.timer"    "$DST/cerberus-ensure.timer"
systemctl daemon-reload

systemctl enable cerberus-web.service cerberus-ensure.timer
systemctl start cerberus-web.service
systemctl start cerberus-ensure.timer

echo
echo "== 状态 =="
systemctl --no-pager --lines=0 status cerberus-web.service | head -5
systemctl --no-pager --lines=0 status cerberus-ensure.timer | head -5
echo
echo "面板: http://$(hostname -I | awk '{print $1}'):8080/"
echo "日志: journalctl -u cerberus-web -f"
echo "自检: tail -f /tmp/cerberus_ensure.log"
