cmake_minimum_required(VERSION 3.8)
project(cerberus_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(dwb_core REQUIRED)
find_package(dwb_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_2d_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

add_library(goal_capture_critic SHARED src/goal_capture_critic.cpp)
target_include_directories(goal_capture_critic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(goal_capture_critic
  dwb_core dwb_msgs geometry_msgs nav_2d_msgs pluginlib rclcpp
)
install(TARGETS goal_capture_critic
  LIBRARY DESTINATION lib
)
install(FILES goal_capture_critic.xml
  DESTINATION share/${PROJECT_NAME}
)
pluginlib_export_plugin_description_file(dwb_core goal_capture_critic.xml)

# Nav2 / EKF 的 launch、参数与行为树，外加 GoalCapture DWB critic 插件。
install(DIRECTORY launch config behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
