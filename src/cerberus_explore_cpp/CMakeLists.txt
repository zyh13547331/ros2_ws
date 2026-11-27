cmake_minimum_required(VERSION 3.8)
project(cerberus_explore_cpp)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# ---------------------------------------------------------------------------
# 按职责拆分：纯算法不依赖 ROS，能被 --selftest 直接调用（车下可验证）。
#   grid.cpp         OccupancyGrid -> 只读栅格视图
#   blacklist.cpp    世界坐标黑名单
#   frontier.cpp     边界检测 / 聚类 / 测地 BFS / 选点
#   explore_node.cpp ROS 侧：订阅、TF、action、模式门控
#   selftest.cpp     合成地图用例（explore_node --selftest）
#   main.cpp         入口
# ---------------------------------------------------------------------------
set(EXPLORE_SOURCES
  src/grid.cpp
  src/blacklist.cpp
  src/frontier.cpp
  src/explore_node.cpp
  src/selftest.cpp
  src/main.cpp
)

add_executable(explore_node ${EXPLORE_SOURCES})
target_include_directories(explore_node PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
ament_target_dependencies(explore_node
  rclcpp rclcpp_action nav2_msgs nav_msgs geometry_msgs std_msgs tf2 tf2_ros
)

install(TARGETS explore_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
