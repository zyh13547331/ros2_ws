#!/usr/bin/env bash
# 安装/卸载开机自启（systemd）：上电后自动拉起整机栈
#
# 用法：
#   sudo bash TOOLS/migrate_x5/install_autostart.sh            # 安装并启用
#   sudo bash TOOLS/migrate_x5/install_autostart.sh --disable  # 停止并禁用
#
# 启动内容与 TOOLS/start_stack.sh 一致（system.launch.py，任务层 follow 模式），
# 需要改参数就编辑 /etc/default/cerberus 里的 LAUNCH_ARGS。
set -euo pipefail

UNIT=/etc/systemd/system/cerberus-stack.service
PANEL_UNIT=/etc/systemd/system/cerberus-panel.service
DEFAULTS=/etc/default/cerberus
LOG_DIR=/var/log/cerberus

if [[ "${1:-}" == "--disable" ]]; then
  systemctl disable --now cerberus-panel.service 2>/dev/null || true
  systemctl disable --now cerberus-stack.service 2>/dev/null || true
  rm -f "$UNIT" "$PANEL_UNIT"
  systemctl daemon-reload
  echo "已禁用并移除 $UNIT / $PANEL_UNIT"
  exit 0
fi

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
echo "workspace: $WORKSPACE"

install -d -m 0755 "$LOG_DIR"
# ROS_LOG_DIR 指向的子目录必须存在，否则 rcl_logging_spdlog 会报
# "Failed to get logging directory"，节点直接退出
install -d -m 0755 "$LOG_DIR/ros"

if [[ ! -f "$DEFAULTS" ]]; then
  cat > "$DEFAULTS" <<'EOF'
# cerberus 整机栈启动参数（传给 system.launch.py）
# 例：定位到已保存地图
#   LAUNCH_ARGS="localization:=amcl map:=/root/ros2_ws/src/cerberus_mapping/maps/room_1029.yaml initial_pose:=0,0,0"
# with_monitor:=true 才会起 monitor_node + remote_bridge（网页/远程控制的前提）
LAUNCH_ARGS="use_task:=true task_mode:=follow with_monitor:=true rviz:=false"
EOF
  chmod 0644 "$DEFAULTS"
  echo "已写入 $DEFAULTS"
fi

cat > "$UNIT" <<EOF
[Unit]
Description=Cerberus robot stack (chassis + lidar + camera + vision + Nav2)
After=network-online.target systemd-udev-settle.service
Wants=network-online.target

[Service]
Type=simple
EnvironmentFile=-$DEFAULTS
# systemd 不给 HOME，rclpy 会因为「Failed to get logging directory」直接退出
Environment=HOME=/root
Environment=ROS_HOME=/root/.ros
Environment=ROS_LOG_DIR=$LOG_DIR/ros
# ROS/TROS 环境只能在 shell 里 source，所以用 bash -lc 起。
# 注意必须用双引号包住整条命令：单引号会让 \$LAUNCH_ARGS 不被展开，
# launch 会报 malformed launch argument。
ExecStart=/bin/bash -lc "source /opt/ros/humble/setup.bash && source /opt/tros/humble/setup.bash && source $WORKSPACE/install/setup.bash && exec ros2 launch cerberus_bringup system.launch.py \$LAUNCH_ARGS"
# 下游节点自己会 respawn，这里只在 launch 整体退出时兜底重启
Restart=on-failure
RestartSec=15
TimeoutStopSec=25
# 停机时先 TERM 整组，超时再 KILL，避免串口被残留进程占住
KillMode=mixed
StandardOutput=append:$LOG_DIR/stack.log
StandardError=append:$LOG_DIR/stack.log

[Install]
WantedBy=multi-user.target
EOF
chmod 0644 "$UNIT"

# ---- 网页面板：独立单元，只跑 HTTP+MQTT 客户端，不拖慢整车栈 ----
# 连本机 mosquitto（apt 安装的 mosquitto.service，监听 0.0.0.0:1883）。
cat > "$PANEL_UNIT" <<EOF
[Unit]
Description=Cerberus web panel (http://0.0.0.0:8080)
After=network-online.target mosquitto.service cerberus-stack.service tailscaled.service
Wants=network-online.target mosquitto.service tailscaled.service

[Service]
Type=simple
WorkingDirectory=$WORKSPACE
Environment=HOME=/root
ExecStart=/usr/bin/python3 $WORKSPACE/TOOLS/web/panel.py --host 0.0.0.0 --port 8080 --broker 100.103.205.8 --broker-port 1883 --device cerberus_01
Restart=on-failure
RestartSec=5
StandardOutput=append:$LOG_DIR/panel.log
StandardError=append:$LOG_DIR/panel.log

[Install]
WantedBy=multi-user.target
EOF
chmod 0644 "$PANEL_UNIT"

systemctl daemon-reload
systemctl enable cerberus-stack.service cerberus-panel.service

# mosquitto 是 apt 包，自启安装时顺手确保它是启用的
systemctl enable mosquitto.service 2>/dev/null || true

echo "已启用 cerberus-stack.service / cerberus-panel.service"
echo "  参数文件: $DEFAULTS"
echo "  日志:     $LOG_DIR/stack.log  $LOG_DIR/panel.log"
echo "  面板:     http://<车IP>:8080"
echo "  立即试跑: systemctl start cerberus-stack cerberus-panel"
echo "  看状态:   systemctl status cerberus-stack cerberus-panel --no-pager"
