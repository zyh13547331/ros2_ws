#!/usr/bin/env bash
# RDK X5 全量依赖安装（TROS Humble）
# 用法: sudo bash TOOLS/migrate_x5/install_deps_x5.sh
set -euo pipefail

echo "== 0. 环境检查 =="
[[ "$(uname -m)" == "aarch64" ]] || { echo "!! 仅支持 aarch64，当前 $(uname -m)"; exit 1; }
. /etc/os-release
[[ "$VERSION_ID" == "22.04" ]] || { echo "!! 需要 Ubuntu 22.04，当前 $VERSION_ID"; exit 1; }
echo "OK: $(uname -m) / $PRETTY_NAME"

# ---------------------------------------------------------------------------
# 1. TROS apt 源
#    地址与 key 以官方文档为准：https://developer.d-robotics.cc/rdk_doc
#    装之前确认 /etc/apt/sources.list.d/ 下没有 packages.ros.org 的 ros2 源，
#    TROS 的 ros-humble-* 与官方源的 ABI 不兼容，不能混装。
# ---------------------------------------------------------------------------
TROS_REPO="${TROS_REPO:-http://archive.d-robotics.cc/ubuntu-rdk-x5}"
TROS_SUITE="${TROS_SUITE:-jammy}"

if ! grep -rqs "$TROS_REPO" /etc/apt/sources.list /etc/apt/sources.list.d/ 2>/dev/null; then
  echo "== 1. 添加 TROS 源 $TROS_REPO =="
  echo "deb [trusted=yes arch=arm64] $TROS_REPO $TROS_SUITE main" \
    > /etc/apt/sources.list.d/drobotics.list
else
  echo "== 1. TROS 源已存在，跳过 =="
fi

# 官方 ROS 源（packages.ros.org）必须保留：X5 上 ros-humble-* 基础包由它提供，
# tros-humble-* 由 d-robotics 源提供并依赖前者，两者是叠加关系，不是互斥关系。
if ! grep -rqs 'packages\.ros\.org' /etc/apt/sources.list /etc/apt/sources.list.d/ 2>/dev/null; then
  echo "!! 未检测到官方 ROS 源，ros-humble-* 将无法安装"
  echo "   请先按 D-Robotics 文档配置 packages.ros.org 后重跑"
  exit 1
fi

apt-get update

# ---------------------------------------------------------------------------
# 2. ROS 运行与构建依赖
#    包名以 TROS 源实际提供为准；缺的包用 rosdep 兜底（第 4 步）。
# ---------------------------------------------------------------------------
echo "== 2. 安装 ROS 依赖 =="
ROS_PKGS=(
  # 基础
  ros-humble-ros-base ros-humble-rclcpp ros-humble-rclpy
  ros-humble-rosidl-default-generators ros-humble-rosidl-default-runtime
  # Nav2 / SLAM / 定位
  ros-humble-nav2-bringup ros-humble-nav2-amcl ros-humble-nav2-planner
  ros-humble-nav2-controller ros-humble-nav2-lifecycle-manager
  ros-humble-slam-toolbox ros-humble-robot-localization ros-humble-map-server
  ros-humble-xacro ros-humble-robot-state-publisher ros-humble-joint-state-publisher
  # 图像 / 消息
  ros-humble-cv-bridge ros-humble-image-transport ros-humble-image-publisher
  ros-humble-camera-info-manager ros-humble-message-filters ros-humble-image-geometry
  ros-humble-tf2-ros ros-humble-tf2-geometry-msgs ros-humble-diagnostic-updater
  # 视觉（X5）：二选一，DnnNode 方案装 dnn_node，裸 hbDNN 方案装 hobot-dnn
  tros-humble-dnn-node tros-humble-hobot-dnn tros-humble-hobot-codec
  tros-humble-hobot-usb-cam tros-humble-mipi-cam
)
APT_OK=(); APT_FAIL=()
for p in "${ROS_PKGS[@]}"; do
  if apt-get install -y --no-install-recommends "$p" >/dev/null 2>&1; then APT_OK+=("$p"); else APT_FAIL+=("$p"); fi
done
echo "已安装 ${#APT_OK[@]} 个；未找到 ${#APT_FAIL[@]} 个"
[[ ${#APT_FAIL[@]} -gt 0 ]] && printf '  - %s\n' "${APT_FAIL[@]}"

# ---------------------------------------------------------------------------
# 3. 系统库：Python 运行时、astra 相机依赖
# ---------------------------------------------------------------------------
echo "== 3. 系统库 =="
apt-get install -y --no-install-recommends \
  python3-serial python3-paho-mqtt python3-yaml python3-numpy \
  libopencv-dev libusb-1.0-0-dev libgflags-dev libgoogle-glog-dev libeigen3-dev \
  libudev-dev pkg-config build-essential cmake git v4l-utils usbutils mosquitto-clients

# libuvc 不在 ubuntu 仓库，astra 的 CMake 用 pkg-config 找它
if ! pkg-config --exists libuvc 2>/dev/null; then
  echo "== 3b. 从源码编译 libuvc =="
  TMP=$(mktemp -d)
  git clone --depth 1 https://github.com/libuvc/libuvc.git "$TMP/libuvc"
  cmake -S "$TMP/libuvc" -B "$TMP/libuvc/build" -DCMAKE_BUILD_TYPE=Release
  cmake --build "$TMP/libuvc/build" -j"$(nproc)"
  cmake --install "$TMP/libuvc/build"
  ldconfig
  rm -rf "$TMP"
fi

# ---------------------------------------------------------------------------
# 4. YDLIDAR SDK（上游 ROS 包通过 CMake find 它，不在 rosdep 里）
# ---------------------------------------------------------------------------
if ! ldconfig -p | grep -q libydlidar_sdk; then
  echo "== 4. 安装 YDLIDAR SDK =="
  TMP=$(mktemp -d)
  git clone --depth 1 https://github.com/YDLIDAR/YDLidar-SDK.git "$TMP/sdk"
  cmake -S "$TMP/sdk" -B "$TMP/sdk/build" -DCMAKE_BUILD_TYPE=Release
  cmake --build "$TMP/sdk/build" -j"$(nproc)"
  cmake --install "$TMP/sdk/build"
  ldconfig
  rm -rf "$TMP"
fi

# ---------------------------------------------------------------------------
# 5. rosdep 兜底（补前面没装上的 ros 包）
# ---------------------------------------------------------------------------
if command -v rosdep >/dev/null; then
  echo "== 5. rosdep =="
  rosdep install --from-paths src --ignore-src --rosdistro humble -r -y || \
    echo "!! rosdep 有失败项，请对照上面的未安装列表手动处理"
else
  echo "== 5. 无 rosdep，跳过（可 apt install python3-rosdep 后手动执行）=="
fi

echo
echo "== 完成 =="
echo "下一步:"
echo "  source /opt/tros/humble/setup.bash"
echo "  colcon build --symlink-install --packages-skip cerberus_vision_cpp"
