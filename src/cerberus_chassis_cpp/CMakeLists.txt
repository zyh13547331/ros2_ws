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

# launch 与参数文件随本包安装。
# 原 cerberus_chassis（ament_python）已整个撤出 src —— 它只剩下 launch 和
# yaml，没有任何 Python 节点代码，留着只会让「底盘是不是还有 Python 实现」
# 继续是个疑问。历史实现见 _archive/python_impl/cerberus_chassis/。
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.py" PATTERN "*.yaml"
)

ament_package()
