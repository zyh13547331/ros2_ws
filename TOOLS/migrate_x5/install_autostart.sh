#!/usr/bin/env bash
# 安装/卸载开机自启（systemd）：上电只启动网页，整机由网页按需拉起
#
# 用法：
#   sudo bash TOOLS/migrate_x5/install_autostart.sh            # 安装并启用
#   sudo bash TOOLS/migrate_x5/install_autostart.sh --disable  # 停止并禁用
#
# 整机栈保留为可按需启动的 systemd 单元，不设为开机自启。
# 固定启动参数见 /etc/default/cerberus，网页模块参数见 /etc/default/cerberus-modules。
set -euo pipefail

UNIT=/etc/systemd/system/cerberus-stack.service
PANEL_UNIT=/etc/systemd/system/cerberus-panel.service
PROBE_UNIT=/etc/systemd/system/cerberus-probe.service
DEFAULTS=/etc/default/cerberus
MODULES=/etc/default/cerberus-modules
LOG_DIR=/var/log/cerberus

if [[ "${1:-}" == "--disable" ]]; then
  systemctl disable --now cerberus-panel.service 2>/dev/null || true
  systemctl disable --now cerberus-probe.service 2>/dev/null || true
  systemctl disable --now cerberus-stack.service 2>/dev/null || true
  rm -f "$UNIT" "$PANEL_UNIT" "$PROBE_UNIT"
  systemctl daemon-reload
  echo "已禁用并移除 $UNIT / $PANEL_UNIT / $PROBE_UNIT"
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

# 网页管理的模块开关。新安装默认空闲上电，避免通电后直接进入跟随；
# 用户可在网页选择跟随启动。现有文件保留，避免覆盖已保存的负载配置。
if [[ ! -f "$MODULES" ]]; then
  cat > "$MODULES" <<'EOF'
MODULE_ARGS="use_camera:=true use_lidar:=true use_vision:=true use_navigation:=true task_mode:=idle"
EOF
  chmod 0644 "$MODULES"
  echo "已写入 $MODULES"
fi

cat > "$UNIT" <<EOF
[Unit]
Description=Cerberus robot stack (chassis + lidar + camera + vision + Nav2)
After=network-online.target systemd-udev-settle.service
Wants=network-online.target
# 【稳定性】无限重启：默认 StartLimitBurst=5/10s 会在连续失败时
# 让服务彻底停车（systemd 报 start-limit-hit 后不再重试），
# 现场只能人工介入。无人值守场景下宁可按 RestartSec 间隔一直重试。
# 注意它属于 [Unit] 段，写到 [Service] 里 systemd 会静默忽略。
StartLimitIntervalSec=0

[Service]
Type=simple
EnvironmentFile=-$DEFAULTS
EnvironmentFile=-$MODULES
# systemd 不给 HOME，rclpy 会因为「Failed to get logging directory」直接退出
Environment=HOME=/root
Environment=ROS_HOME=/root/.ros
Environment=ROS_LOG_DIR=$LOG_DIR/ros
# ROS/TROS 环境只能在 shell 里 source，所以用 bash -lc 起。
# 注意必须用双引号包住整条命令：单引号会让 \$LAUNCH_ARGS 不被展开，
# launch 会报 malformed launch argument。
#
# ExecStartPre：清扫 /dev/shm 里上一次进程崩溃/被 OOM 杀掉留下的
# FastDDS 孤儿段。不清的话这些无主段会让 DDS 发现变慢、bond 唤醒
# 频率虚高（实测 lifecycle_manager 多吃 3~7% CPU）。
# + 前缀表示忽略退出码——清理失败绝不能阻止整机栈启动；
# 脚本只删「没有任何进程 mmap/open」的段，不会动 panel/probe 正在用的段。
+ExecStartPre=$WORKSPACE/TOOLS/clean_shm.sh
ExecStart=/bin/bash -lc "source /opt/ros/humble/setup.bash && source /opt/tros/humble/setup.bash && source $WORKSPACE/install/setup.bash && exec ros2 launch cerberus_bringup_cpp system.launch.py \$LAUNCH_ARGS \$MODULE_ARGS"
# 下游节点自己会 respawn，这里只在 launch 整体退出时兜底重启
Restart=on-failure
RestartSec=15
# 10s 足够 ros2 launch 优雅关节点；拖到 25s 时用户在网页上等得以为没反应
TimeoutStopSec=10
# 必须是 control-group：mixed 只把 SIGTERM 发给主进程（bash -> ros2 launch），
# 雷达/相机要等 launch 转发或超时被 SIGKILL，所以「停止整机」后雷达还在转。
# control-group 让整组立刻收到 SIGTERM，停得快也干净。
KillMode=control-group
StandardOutput=append:$LOG_DIR/stack.log
StandardError=append:$LOG_DIR/stack.log

[Install]
WantedBy=multi-user.target
EOF
chmod 0644 "$UNIT"

# ---- 网页面板：独立单元，只跑 HTTP+MQTT 客户端，不拖慢整车栈 ----
# 连本机 mosquitto（apt 安装的 mosquitto.service，监听 0.0.0.0:1883）。
# --probe 指向本机 ros_probe；探针没起时建图卡片显示未连接，其余不受影响。
cat > "$PANEL_UNIT" <<EOF
[Unit]
Description=Cerberus web panel (http://0.0.0.0:8080)
After=network-online.target mosquitto.service cerberus-stack.service tailscaled.service
Wants=network-online.target mosquitto.service tailscaled.service

[Service]
Type=simple
WorkingDirectory=$WORKSPACE
Environment=HOME=/root
ExecStart=/usr/bin/python3 $WORKSPACE/TOOLS/web/panel.py --host 0.0.0.0 --port 8080 --broker 100.103.205.8 --broker-port 1883 --device cerberus_01 --probe http://127.0.0.1:8095
Restart=on-failure
RestartSec=5
StandardOutput=append:$LOG_DIR/panel.log
StandardError=append:$LOG_DIR/panel.log

[Install]
WantedBy=multi-user.target
EOF
chmod 0644 "$PANEL_UNIT"

# ---- 建图/地图/系统探针：只在车上跑，只监听 127.0.0.1，panel 反代 ----
# 它需要 source 过 ROS 的 Python（rclpy/numpy），所以同样走 bash -lc。
# 注意：探针能 systemctl stop/start cerberus-stack（建图互斥），所以和
# stack 一样跑 root；探针挂了不影响遥控/遥测（MQTT 链路独立）。
cat > "$PROBE_UNIT" <<EOF
[Unit]
Description=Cerberus ROS probe for web console (127.0.0.1:8095)
After=network-online.target cerberus-stack.service
Wants=network-online.target

[Service]
Type=simple
WorkingDirectory=$WORKSPACE
Environment=HOME=/root
Environment=ROS_HOME=/root/.ros
Environment=ROS_LOG_DIR=$LOG_DIR/ros
ExecStart=/bin/bash -lc "source /opt/ros/humble/setup.bash && source /opt/tros/humble/setup.bash && source $WORKSPACE/install/setup.bash && exec ros2 run cerberus_probe_cpp ros_probe_cpp --host 127.0.0.1 --port 8095"
Restart=on-failure
RestartSec=5
# 停探针时顺手停掉它拉起的建图（子进程同组）
KillMode=mixed
TimeoutStopSec=40
StandardOutput=append:$LOG_DIR/probe.log
StandardError=append:$LOG_DIR/probe.log

[Install]
WantedBy=multi-user.target
EOF
chmod 0644 "$PROBE_UNIT"

systemctl daemon-reload
systemctl disable cerberus-stack.service 2>/dev/null || true
systemctl enable cerberus-panel.service cerberus-probe.service

# mosquitto 是 apt 包，自启安装时顺手确保它是启用的
systemctl enable mosquitto.service 2>/dev/null || true

# ---- 稳定性配套 ----
# ① 内核参数：swappiness 60->10。唯一 swap 是 eMMC 上的 /swapfile，
#    60 会让内存压力直接变成 IO 风暴（整机假死，比 OOM kill 更难恢复）。
SYSCTL_CONF=/etc/sysctl.d/99-cerberus-stability.conf
if [[ -f "$(dirname "${BASH_SOURCE[0]}")/99-cerberus-stability.conf" ]]; then
  install -m 0644 "$(dirname "${BASH_SOURCE[0]}")/99-cerberus-stability.conf" "$SYSCTL_CONF"
  sysctl -p "$SYSCTL_CONF" >/dev/null 2>&1 || true
  echo "已安装 $SYSCTL_CONF"
fi

# ② zramswap：RDK X5 的 6.1.83 定制内核没有 zram 模块，这个单元必然
#    failed（且会一直挂在 systemctl --failed 里制造噪声）。直接 mask。
if ! modprobe zram 2>/dev/null; then
  systemctl mask zramswap.service >/dev/null 2>&1 || true
  systemctl reset-failed zramswap.service >/dev/null 2>&1 || true
  echo "已 mask zramswap.service（内核无 zram 模块）"
fi

# ③ 日志轮转：镜像没预装 logrotate，用自带脚本 + timer。
#    stack.log 由 systemd append: 写，必须 copytruncate 语义（脚本已处理）。
INSTALL_DIR="$(dirname "${BASH_SOURCE[0]}")"
if [[ -x "$WORKSPACE/TOOLS/rotate_logs.sh" ]]; then
  sed "s#/root/ros2_ws#${WORKSPACE}#" \
    "$INSTALL_DIR/cerberus-logrotate.service" \
    > /etc/systemd/system/cerberus-logrotate.service
  install -m 0644 "$INSTALL_DIR/cerberus-logrotate.timer" \
    /etc/systemd/system/cerberus-logrotate.timer
  systemctl daemon-reload
  systemctl enable --now cerberus-logrotate.timer >/dev/null 2>&1 || true
  echo "已启用 cerberus-logrotate.timer"
fi

# ④ 启动前清理 /dev/shm 孤儿段：由 cerberus-stack.service 的 ExecStartPre 完成，
#    这里只确保脚本可执行。
[[ -f "$WORKSPACE/TOOLS/clean_shm.sh" ]] && chmod +x "$WORKSPACE/TOOLS/clean_shm.sh"

echo "已启用 cerberus-panel.service / cerberus-probe.service；整机栈由网页按需启动"
echo "  参数文件: $DEFAULTS"
echo "  模块文件: $MODULES"
echo "  日志:     $LOG_DIR/stack.log  $LOG_DIR/panel.log  $LOG_DIR/probe.log"
echo "  面板:     http://<车IP>:8080"
echo "  看状态:   systemctl status cerberus-panel cerberus-probe cerberus-stack --no-pager"
