cmake_minimum_required(VERSION 3.8)
project(cerberus_task_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(cerberus_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# 按职责拆：源表/限幅、视觉联动、节点本体、入口各自一个文件。
#   纯逻辑  mode_params / source_table
#   外部交互 vision_link
#   装配    mode_manager_node
#   入口    main
set(TASK_SOURCES
  src/mode_params.cpp
  src/source_table.cpp
  src/vision_link.cpp
  src/mode_manager_node.cpp
  src/main.cpp
)

add_executable(mode_manager ${TASK_SOURCES})
target_include_directories(mode_manager PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(mode_manager
  rclcpp cerberus_msgs geometry_msgs std_msgs std_srvs
)

install(TARGETS mode_manager
  DESTINATION lib/${PROJECT_NAME})

# launch 与参数文件随本包安装。
# 原 cerberus_task（ament_python）已整个撤出 src —— 它只剩 launch 和 yaml，
# 没有任何 Python 节点代码。历史实现见 _archive/python_impl/cerberus_task/。
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.py" PATTERN "*.yaml"
)

install(DIRECTORY include/
  DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()