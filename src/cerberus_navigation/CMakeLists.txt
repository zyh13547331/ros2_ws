cmake_minimum_required(VERSION 3.8)
project(cerberus_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# 本包是**纯配置包**：没有节点、没有编译产物，只承载 Nav2 / EKF 的
# launch、参数与行为树。
#
# 2026-11 从 ament_python 改为 ament_cmake：原来的 ament_python 只是
# 为了给 setup.py 提供 packages=find_packages()，而包里连一个 Python
# 模块都没有（只有一个 __init__.py 空文件）。改成 cmake 后这个包不再
# 需要 Python，也就不再是「没在用的 Python 包」。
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
