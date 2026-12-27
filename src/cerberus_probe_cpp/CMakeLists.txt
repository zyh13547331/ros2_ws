cmake_minimum_required(VERSION 3.8)
project(cerberus_probe_cpp)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nlohmann_json REQUIRED)
# 【2026-12-12】健康看板要订 /cerberus/detections 与 /cerberus/task/status，
# 两者都是 cerberus_msgs 里的消息（DetectionArray / TaskStatus）。
find_package(cerberus_msgs REQUIRED)

# cpp-httplib 与 zlib 不是 ROS 包
find_path(HTTPLIB_INCLUDE_DIR httplib.h HINTS /usr/include /usr/local/include)
find_library(HTTPLIB_LIBRARY NAMES cpp-httplib httplib HINTS /usr/lib /usr/lib/aarch64-linux-gnu /usr/local/lib)
find_package(ZLIB REQUIRED)
if(NOT HTTPLIB_INCLUDE_DIR)
  message(FATAL_ERROR "Missing httplib.h. Install: apt-get install -y libcpp-httplib-dev")
endif()

# ---------------------------------------------------------------------------
# 按职责拆分（每个文件只做一件事）：
#   png.cpp            PNG 编码（只用 zlib）
#   pose.cpp           TF 查询 / 位姿复合
#   map_render.cpp     栅格图着色 + 车位姿绘制
#   map_store.cpp      已存地图枚举/删除
#   poi_store.cpp      地图命名点位（POI）读写
#   module_config.cpp  整机模块设置读写与校验
#   process_ctl.cpp    systemd / 建图进程 / 保存进程
#   probe_node.cpp     ROS 订阅与快照
#   main.cpp           HTTP 路由 + 入口
# ---------------------------------------------------------------------------
set(PROBE_SOURCES
  src/png.cpp
  src/pose.cpp
  src/map_render.cpp
  src/map_store.cpp
  src/poi_store.cpp
  src/module_config.cpp
  src/process_ctl.cpp
  src/probe_node.cpp
  src/main.cpp
)

add_executable(ros_probe_cpp ${PROBE_SOURCES})
target_include_directories(ros_probe_cpp PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${HTTPLIB_INCLUDE_DIR}"
)
if(HTTPLIB_LIBRARY)
  target_link_libraries(ros_probe_cpp "${HTTPLIB_LIBRARY}")
endif()
target_link_libraries(ros_probe_cpp ZLIB::ZLIB)
ament_target_dependencies(ros_probe_cpp
  rclcpp nav_msgs sensor_msgs std_msgs geometry_msgs
  tf2 tf2_ros nlohmann_json cerberus_msgs
)

install(TARGETS ros_probe_cpp DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# R24：ProcessCtl::systemctl 超时逻辑单测（假 systemctl，无 ROS 依赖）
if(BUILD_TESTING)
  add_executable(test_process_ctl test/test_process_ctl.cpp src/process_ctl.cpp)
  target_include_directories(test_process_ctl PRIVATE include)
endif()

ament_package()
