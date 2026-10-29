#!/usr/bin/env bash
# Save the current SLAM map and posegraph using the sourced ROS environment.
# Usage:
#   ./save_map.sh                     # 自动命名 room_MMDD_HHMM
#   ./save_map.sh room_1030           # 存到 cerberus_mapping/maps/room_1030
#   ./save_map.sh /abs/path/room_1030 # 指定完整前缀（不带扩展名）
set -e

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "${WS_DIR}/install/setup.bash"

exec python3 "${WS_DIR}/save_map.py" "$@"
