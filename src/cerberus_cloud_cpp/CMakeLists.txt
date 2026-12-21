cmake_minimum_required(VERSION 3.8)
project(cerberus_cloud_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)

# 按职责拆分：
#   cloud_params      参数与默认值
#   audio_player      TTS / ffmpeg / aplay / 借麦克风（外部命令都在这里）
#   cloud_gateway_node 窗口状态、咨询 worker、网页播报 worker
#   main              入口
add_executable(cloud_gateway_node
  src/cloud_params.cpp
  src/action_policy.cpp
  src/audio_player.cpp
  src/cloud_gateway_node.cpp
  src/main.cpp
)
target_include_directories(cloud_gateway_node PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
ament_target_dependencies(cloud_gateway_node
  ament_index_cpp rclcpp std_msgs std_srvs nlohmann_json
  nav_msgs sensor_msgs diagnostic_msgs
)

install(TARGETS cloud_gateway_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

# 兜底语音：断网时播这句
install(DIRECTORY media/
  DESTINATION share/${PROJECT_NAME}/media
  OPTIONAL)

if(BUILD_TESTING)
  add_executable(action_policy_test
    test/action_policy_test.cpp
    src/action_policy.cpp
  )
  target_include_directories(action_policy_test PRIVATE include)
  target_link_libraries(action_policy_test PRIVATE nlohmann_json::nlohmann_json)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
