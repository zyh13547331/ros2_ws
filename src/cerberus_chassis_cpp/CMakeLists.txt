cmake_minimum_required(VERSION 3.8)
project(cerberus_chassis_cpp)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# 底盘驱动 C++ 版：1:1 移植自 cerberus_chassis（Python）。
# 可执行名仍是 chassis_driver，节点名/话题/服务/参数与 Python 版完全一致，
# launch 通过 package 名区分实现（见 cerberus_chassis/launch/chassis_driver.launch.py
# 的 impl 参数）。Python 版保留，未在实车上验证前不要切换默认值。
# 节点本体 + 协议编解码。其余逻辑都是 header-only 的类（每个类一个文件，
# 见 include/cerberus_chassis_cpp/），按职责拆分以便单独审查。
add_executable(chassis_driver
  src/chassis_driver_node.cpp
  src/protocol.cpp
)
target_include_directories(chassis_driver PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
ament_target_dependencies(chassis_driver
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_srvs
  diagnostic_msgs
  tf2_ros
)

install(TARGETS chassis_driver DESTINATION lib/${PROJECT_NAME})

# 超声波 -> PointCloud2 桥接（2026-12-09）。
#
# 为什么单独一个节点：Nav2 的 ObstacleLayer 不直接吃 sensor_msgs/Range。
# local_costmap 已经有 scan / semantic / low_obs 三个 PointCloud2 源
# 在正常工作（实测 127/127 点进代价地图），把超声波也转成点云就能复用
# 这条已验证的通路，不用另开 RangeSensorLayer 那套扇形模型参数。
#
# 放在底盘包里而不是 vision 包：数据源是底盘固件的上行帧，
# 与相机无关；vision 包在没有 hbDNN 的机器上会被整个跳过。
add_executable(ultrasonic_cloud_node
  src/ultrasonic_cloud_node.cpp
)
target_include_directories(ultrasonic_cloud_node PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
# Eigen 只用到了 Isometry3d/Quaternion，走系统头即可（无 find_package 依赖）
ament_target_dependencies(ultrasonic_cloud_node
  rclcpp
  sensor_msgs
  tf2_ros
)

install(TARGETS ultrasonic_cloud_node DESTINATION lib/${PROJECT_NAME})

# launch 与参数文件随本包安装。
# 原 cerberus_chassis（ament_python）已整个撤出 src —— 它只剩下 launch 和
# yaml，没有任何 Python 节点代码，留着只会让「底盘是不是还有 Python 实现」
# 继续是个疑问。历史实现见 _archive/python_impl/cerberus_chassis/。
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.py" PATTERN "*.yaml"
)

# 轮速死区抖振的回归测试。
# 抖振的数学（长期平均 == 原始指令）是整个功能正确性的根基，
# 算错了车会走偏，所以必须能被自动验证，不能只靠人肉看日志。
#
# 默认【不】编译：本仓库的构建入口 tools/cerberus.sh 不传 BUILD_TESTING，
# 它默认 OFF。要跑测试时显式打开：
#   ./tools/cerberus.sh build cerberus_chassis_cpp --cmake-args -DBUILD_TESTING=ON
#   source /opt/ros/humble/setup.bash
#   build/native/build/cerberus_chassis_cpp/test_wheel_dither
if(BUILD_TESTING)
  add_executable(test_wheel_dither test/test_wheel_dither.cpp)
  target_include_directories(test_wheel_dither PRIVATE include)
  ament_target_dependencies(test_wheel_dither
    rclcpp
    geometry_msgs
  )
  # 三项增强影子模块（步 6/7/8）纯逻辑测试：不依赖 ROS 运行时可跑
  add_executable(test_shadow_modules test/test_shadow_modules.cpp)
  target_include_directories(test_shadow_modules PRIVATE include)
  # R24：协议增量解析单测（纯逻辑）
  add_executable(test_frame_parser test/test_frame_parser.cpp)
  target_include_directories(test_frame_parser PRIVATE include)
endif()

ament_package()
