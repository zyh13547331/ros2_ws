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
find_package(action_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# 本包只保留 Cerberus 集成层（状态桥接 + launch + 参数）；
# 探索算法来自 src/frontier_exploration_ros2（上游 frontier_exploration_ros2）。
add_executable(explore_bridge src/explore_bridge.cpp)
ament_target_dependencies(explore_bridge
  rclcpp action_msgs std_msgs visualization_msgs
)

install(TARGETS explore_bridge DESTINATION lib/${PROJECT_NAME})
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
