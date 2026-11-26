#!/usr/bin/env bash
# 在 SSH / VS Code Remote 会话里启动整机建图，并把 RViz 显示到本机已有的 X 桌面
#
# 内容 = cerberus_bringup_cpp 的 bringup.launch.py（底盘 + URDF + 雷达 + slam + rviz），
# 各包自己的 launch 只起自己的节点，编排全在 bringup 包。
#
# 用法：
#   ~/ros2_ws/mapping.sh                      # 自动挑一个支持 GLX 的显示
#   DISPLAY=:0 ~/ros2_ws/mapping.sh           # 手动指定显示
#   ~/ros2_ws/mapping.sh port:=/dev/ttyS1     # 透传 launch 参数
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

source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS_DIR/install/setup.bash"

exec ros2 launch cerberus_bringup_cpp bringup.launch.py "$@"
