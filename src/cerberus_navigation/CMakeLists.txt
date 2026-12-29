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
# 交叉编译（aarch64）时，CMake 会自动给 build-tree 加 -Wl,-rpath,/opt/ros/humble/lib
# （sysroot 前缀被剥掉），ld 解析 libdwb_core 的 NEEDED 依赖时会优先搜它，命中宿主
# 的 x86 libnav2_util_core.so -> "file in wrong format"。关掉 build rpath，让 ld 用
# -L（sysroot/opt/ros/humble/lib）解析；运行时靠 setup.bash 的 LD_LIBRARY_PATH。
set_target_properties(goal_capture_critic PROPERTIES SKIP_BUILD_RPATH TRUE)
# 交叉编译时 tools/cerberus.sh 会 source 宿主 /opt/ros/humble/setup.bash，
# LD_LIBRARY_PATH 里带着宿主 x86 的 /opt/ros/humble/lib；ld 解析 libdwb_core 的
# NEEDED 依赖时会走到它 -> "file in wrong format"。把 sysroot 库目录放进
# -rpath-link（ld 搜索 NEEDED 时优先级最高）就能先命中 aarch64 版本。
if(CMAKE_SYSROOT)
  target_link_options(goal_capture_critic PRIVATE
    "-Wl,-rpath-link,${CMAKE_SYSROOT}/opt/ros/humble/lib")
endif()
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
