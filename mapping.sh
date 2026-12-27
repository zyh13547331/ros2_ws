#!/usr/bin/env bash
# 在 SSH / VS Code Remote 会话里启动**建图**，并把 RViz 显示到本机已有的 X 桌面
#
# 内容 = cerberus_mapping 的 mapping.launch.py（URDF + 底盘 + 雷达 + EKF + SLAM + rviz），
# 与网页「开始建图」走同一入口；未指定 backend:= 时默认用 slam_toolbox
# （cartographer_ros 本机未安装，且探索需要 slam_toolbox 的 /map）。
#
# 注意：建图与常驻整机栈（cerberus-stack.service）互斥——二者会抢雷达串口和
# odom->base_footprint TF。命令行启动前必须先停掉整机栈，本脚本会检查并拒绝
# 在整机栈运行时启动（请先 `sudo systemctl stop cerberus-stack`，建图完成后
# `sudo systemctl start cerberus-stack`）。网页「开始建图」会自动做这套互斥。
#
# 用法：
#   ./mapping.sh                              # 自动挑 GLX 显示，backend 默认 slam_toolbox
#   DISPLAY=:0 ./mapping.sh                   # 手动指定显示
#   ./mapping.sh rviz:=true                   # 透传 launch 参数（可用参数见 CONTROL_COMMANDS.md）
#   ./mapping.sh backend:=cartographer        # 显式指定后端
#
# 背景：ssh 登录时 DISPLAY 为空 → rviz2 连不上 X，直接闪退。
# 更隐蔽的坑：接了 VNC 也不算数，因为 RViz 用 Ogre 渲染，必须有 GLX/OpenGL。
# 本机 TightVNC (:1 / 5901) 的服务端没有编译 GLX（strings /usr/bin/Xvnc | grep -c GLX == 0），
# RViz 在其中必然 SIGABRT；而本机 Xorg :0 带 GLX，能正常渲染。
# 所以这里按「有无 GLX」来挑显示，并建议用 x11vnc 共享 :0 给 VNC 看。
set -e

# XAUTHORITY 必须在探测之前就设好，否则 xdpyinfo 可能因认证失败而误判
export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"

# 合格判据：能连上 且 服务端带 GLX
probe_glx() {
    command -v xdpyinfo >/dev/null 2>&1 || return 1
    timeout 3 xdpyinfo -display "$1" 2>/dev/null | grep -qE '^[[:space:]]+GLX([[:space:]]|$)'
}
# 只求能连上（QT 能起来，但 RViz 仍会因缺 OpenGL 崩溃）
probe_any() {
    command -v xdpyinfo >/dev/null 2>&1 || return 0
    timeout 3 xdpyinfo -display "$1" >/dev/null 2>&1
}

detect_display() {
    local d
    # 非本地 ":N" 形式（如 ssh -X 的 host:10.0）直接信任，不做本地探测
    if [ -n "${DISPLAY:-}" ] && [ "${DISPLAY#:}" = "${DISPLAY}" ]; then
        echo "$DISPLAY"; return 0
    fi
    # 已有的本地 DISPLAY 若带 GLX，就沿用
    if [ -n "${DISPLAY:-}" ]; then
        if probe_glx "$DISPLAY"; then echo "$DISPLAY"; return 0; fi
        echo "警告：DISPLAY=$DISPLAY 不支持 GLX，RViz 在其中会崩溃；改选其它显示。" >&2
    fi
    # 注意：不要用 /tmp/.X11-unix/X<n> 文件是否存在来判断显示 ——
    # 本机 Xorg :0 的文件系统 socket 已被删除，只剩抽象 socket（ss -xl 可见
    # @/tmp/.X11-unix/X0），但 :0 完全可用。直接用 xdpyinfo 连一次才是可靠判据。
    for d in :0 :1 :2 :3; do probe_glx "$d" && { echo "$d"; return 0; }; done
    for d in :0 :1 :2 :3; do probe_any "$d" && { echo "$d"; return 0; }; done
    return 1
}

if ! DISPLAY="$(detect_display)"; then
    echo "错误：找不到可用的 X 显示（看不到 RViz 界面就是这个原因）。" >&2
    echo "若走 VNC，请让 VNC 共享带 GLX 的 :0，例如：" >&2
    echo "  x11vnc -display :0 -auth \$HOME/.Xauthority -rfbport 5902 -forever -shared -bg" >&2
    exit 1
fi
export DISPLAY

echo "使用显示 DISPLAY=$DISPLAY (XAUTHORITY=$XAUTHORITY)"

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 与常驻整机栈互斥：整机栈占着雷达串口和 odom->base_footprint TF，
# 同时启动会出现两个雷达驱动抢串口 / 两个 TF 发布者。
if systemctl is-active --quiet cerberus-stack 2>/dev/null; then
    echo "错误：cerberus-stack.service 正在运行，建图与整机栈互斥。" >&2
    echo "      先停止：sudo systemctl stop cerberus-stack" >&2
    echo "      建图完成后再：sudo systemctl start cerberus-stack" >&2
    exit 1
fi

# cartographer_ros 本机未安装，默认用 slam_toolbox；用户显式传 backend:= 时不覆盖。
HAVE_BACKEND=0
for a in "$@"; do
    case "$a" in
        backend:=*) HAVE_BACKEND=1 ;;
    esac
done
if [ "$HAVE_BACKEND" -eq 0 ]; then
    echo "提示：未指定 backend:=，默认使用 slam_toolbox（cartographer_ros 本机未安装）"
    set -- backend:=slam_toolbox "$@"
fi

source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS_DIR/install/setup.bash"

exec ros2 launch cerberus_mapping mapping.launch.py "$@"
