#!/usr/bin/env bash
# 一键启动全链路仿真演示：Gazebo(GUI) + 全部 ROS 节点 + 网页控制台，并自动打开浏览器。
# 用法：bash sim/scripts/run_demo.sh [--no-gui]
# 按 Ctrl+C 停止并清理所有仿真进程。

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SIM="$ROOT/sim"
GUI=true
for arg in "$@"; do
  case "$arg" in
    --no-gui) GUI=false ;;
    *) echo "未知参数: $arg（仅支持 --no-gui）"; exit 2 ;;
  esac
done

cd "$ROOT" || exit 1
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash || exit 1
# shellcheck disable=SC1091
source build/native/install/setup.bash || exit 1
# shellcheck disable=SC1091
source build/sim/install/setup.bash || exit 1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
mkdir -p "$SIM/logs"

echo "[run_demo] 清理旧进程…"
bash "$SIM/scripts/cleanup_sim.sh" >/dev/null 2>&1

LAUNCH_LOG="$SIM/logs/demo_launch.log"
CONSOLE_LOG="$SIM/logs/sim_console.log"
PANEL_LOG="$SIM/logs/sim_panel.log"
: >"$LAUNCH_LOG"
: >"$CONSOLE_LOG"
: >"$PANEL_LOG"

LAUNCH_PID=""
CONSOLE_PID=""
PANEL_PID=""
cleanup() {
  echo ""
  echo "[run_demo] 正在停止仿真并清理…"
  if [ -n "$PANEL_PID" ]; then kill "$PANEL_PID" 2>/dev/null; fi
  if [ -n "$CONSOLE_PID" ]; then kill "$CONSOLE_PID" 2>/dev/null; fi
  if [ -n "$LAUNCH_PID" ]; then kill "$LAUNCH_PID" 2>/dev/null; fi
  bash "$SIM/scripts/cleanup_sim.sh" >/dev/null 2>&1
  echo "[run_demo] 已停止并清理"
}
trap cleanup EXIT INT TERM

echo "[run_demo] 启动 Gazebo + 全链路（gui=$GUI），日志：$LAUNCH_LOG"
ros2 launch cerberus_sim full.launch.py gui:="$GUI" >"$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!

echo "[run_demo] 启动板端 Web 控制台（8080），日志：$PANEL_LOG"
/usr/bin/python3 "$SIM/scripts/sim_panel.py" >"$PANEL_LOG" 2>&1 &
PANEL_PID=$!

echo "[run_demo] 启动新手网页控制台（8765），日志：$CONSOLE_LOG"
/usr/bin/python3 "$SIM/scripts/sim_console.py" >"$CONSOLE_LOG" 2>&1 &
CONSOLE_PID=$!

URL="http://127.0.0.1:8080/"
CONSOLE_URL="http://127.0.0.1:8765/"
for _ in $(seq 1 40); do
  if /usr/bin/python3 -c "import urllib.request; urllib.request.build_opener(urllib.request.ProxyHandler({})).open('${URL}', timeout=0.5).read()" >/dev/null 2>&1; then
    break
  fi
  sleep 0.5
done
for _ in $(seq 1 20); do
  if /usr/bin/python3 -c "import urllib.request; urllib.request.build_opener(urllib.request.ProxyHandler({})).open('${CONSOLE_URL}api/state', timeout=0.5).read()" >/dev/null 2>&1; then
    break
  fi
  sleep 0.5
done

if [ -x /mnt/c/Windows/System32/cmd.exe ]; then
  (cd /mnt/c && /mnt/c/Windows/System32/cmd.exe /c start "" "$URL" >/dev/null 2>&1) || true
elif command -v xdg-open >/dev/null 2>&1; then
  xdg-open "$URL" >/dev/null 2>&1 || true
fi

echo ""
echo "=============================================================="
echo "  板端控制台（自动打开）：$URL"
echo "  新手控制台（语音/一键演示）：$CONSOLE_URL"
echo "  （没自动弹出就把地址复制到浏览器）"
echo "  等 20~40 秒全链路就绪后：板端页可视频/遥控/模式/急停/导航"
echo "  新手页可按住方向键开车、发语音、自动走一圈"
echo "  随时可按页面右下角红色“急停”按钮"
echo "  按 Ctrl+C 停止仿真并自动清理"
echo "=============================================================="
echo ""

wait "$LAUNCH_PID"
