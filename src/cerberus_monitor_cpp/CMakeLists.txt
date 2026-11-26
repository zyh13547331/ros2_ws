cmake_minimum_required(VERSION 3.8)
project(cerberus_monitor_cpp)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(cerberus_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)

# libmosquitto 不是 ROS 包，用 find_path/find_library 定位（由 libmosquitto-dev 提供）
find_path(MOSQUITTO_INCLUDE_DIR mosquitto.h
  HINTS /usr/include /usr/local/include)
find_library(MOSQUITTO_LIBRARY NAMES mosquitto
  HINTS /usr/lib /usr/lib/aarch64-linux-gnu /usr/local/lib)
if(NOT MOSQUITTO_INCLUDE_DIR OR NOT MOSQUITTO_LIBRARY)
  message(FATAL_ERROR
    "Missing libmosquitto. Install it with: apt-get install -y libmosquitto-dev")
endif()

set(COMMON_SOURCES src/mqtt_client.cpp src/sysinfo.cpp)
set(COMMON_DEPS
  rclcpp rclcpp_action cerberus_msgs action_msgs nav2_msgs nav_msgs
  sensor_msgs std_msgs geometry_msgs diagnostic_msgs std_srvs
  tf2 tf2_ros tf2_geometry_msgs nlohmann_json
)

# ---------------------------------------------------------------------------
# monitor_node：ROS <-> MQTT 搬运桥。
# 节点名/话题名/参数名与 cerberus_monitor/monitor_node.py 完全一致；
# launch 通过包名切换实现（见 bringup.launch.py 的 monitor_impl）。
# ---------------------------------------------------------------------------
add_executable(monitor_node src/monitor_node.cpp ${COMMON_SOURCES})
target_include_directories(monitor_node PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${MOSQUITTO_INCLUDE_DIR}"
)
target_link_libraries(monitor_node "${MOSQUITTO_LIBRARY}")
ament_target_dependencies(monitor_node ${COMMON_DEPS})
install(TARGETS monitor_node DESTINATION lib/${PROJECT_NAME})

# ---------------------------------------------------------------------------
# remote_bridge：MQTT 命令 -> ROS 服务/动作的业务执行器。
# 与 monitor_node.py / remote_bridge.py 一一对应，可无缝替换。
# ---------------------------------------------------------------------------
add_executable(remote_bridge src/remote_bridge.cpp ${COMMON_SOURCES})
target_include_directories(remote_bridge PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${MOSQUITTO_INCLUDE_DIR}"
)
target_link_libraries(remote_bridge "${MOSQUITTO_LIBRARY}")
ament_target_dependencies(remote_bridge ${COMMON_DEPS})
install(TARGETS remote_bridge DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
