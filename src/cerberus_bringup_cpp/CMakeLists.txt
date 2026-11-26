cmake_minimum_required(VERSION 3.8)
project(cerberus_bringup_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

# set_initial_pose：给 amcl 发初始位姿的一次性工具（bringup 的
# initial_pose:= 用它）。2026-11 从 Python 移植为 C++：原来只有一份
# Python 实现，每次上电都起一个解释器，纯属为 30 行逻辑付启动开销。
add_executable(set_initial_pose src/set_initial_pose.cpp)
ament_target_dependencies(set_initial_pose rclcpp geometry_msgs)

install(TARGETS set_initial_pose
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# launch/config/rviz 里 config、rviz 未随仓库提交，只安装实际存在的目录
foreach(dir launch config rviz)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${dir}")
    install(DIRECTORY ${dir} DESTINATION share/${PROJECT_NAME})
  endif()
endforeach()

ament_package()
