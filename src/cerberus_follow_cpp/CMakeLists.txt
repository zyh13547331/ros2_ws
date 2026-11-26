cmake_minimum_required(VERSION 3.8)
project(cerberus_follow_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cerberus_msgs REQUIRED)

# 固定拆分：每个 .cpp 一个职责，节点本体只做装配与控制周期。
#
# 分层（下层不知道上层存在）：
#   纯计算  util / depth_frame / project / obstacle / scan_view /
#           tf_math / velocity_shaper / follow_control / search_planner
#   状态    target_tracker / state_reporter
#   依赖ROS params / motion_guard / nav2_goal_client / follow_person_node
#   入口    main
set(FOLLOW_SOURCES
  src/params.cpp
  src/depth_frame.cpp
  src/project.cpp
  src/obstacle.cpp
  src/scan_view.cpp
  src/tf_math.cpp
  src/velocity_shaper.cpp
  src/follow_control.cpp
  src/search_planner.cpp
  src/target_tracker.cpp
  src/state_reporter.cpp
  src/motion_guard.cpp
  src/nav2_goal_client.cpp
  src/follow_person_node.cpp
  src/main.cpp
)

add_executable(follow_person ${FOLLOW_SOURCES})
target_include_directories(follow_person PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(follow_person
  rclcpp rclcpp_action action_msgs geometry_msgs nav2_msgs
  sensor_msgs std_msgs tf2 tf2_ros cerberus_msgs
)

install(TARGETS follow_person
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()