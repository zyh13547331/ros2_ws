cmake_minimum_required(VERSION 3.8)
project(cerberus_voice_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(cerberus_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
# ALSA 采集（libasound2-dev）：语音节点直接读麦克风，不走 usb_camera 那套
find_package(ALSA REQUIRED)

# 允许交叉编译时用 -DSHERPA_ROOT=... 指向 sysroot 里的副本；
# 不传则沿用板子上的安装位置，板端构建行为不变。
set(SHERPA_ROOT "/root/.local/lib/python3.10/site-packages/sherpa_onnx"
  CACHE PATH "sherpa-onnx 安装根目录（含 include/ 与 lib/）")

add_executable(voice_control_node
  src/voice_control_node.cpp
  src/asr_engine.cpp
  src/audio_capture.cpp
  src/command_map.cpp
  src/wav_reader.cpp
)
target_compile_features(voice_control_node PRIVATE cxx_std_17)
# 全部走 keyword(PRIVATE) 签名：ament_target_dependencies 内部用的是 plain
# 签名，和下面的 PRIVATE target_link_libraries 混用会被 CMake 拒绝。
# find_package 已导出 *_TARGETS / *_INCLUDE_DIRS，直接引用等价于旧写法。
target_include_directories(voice_control_node PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${SHERPA_ROOT}/include"
  ${ALSA_INCLUDE_DIRS}
  ${rclcpp_INCLUDE_DIRS}
  ${std_msgs_INCLUDE_DIRS}
  ${std_srvs_INCLUDE_DIRS}
  ${cerberus_msgs_INCLUDE_DIRS}
  ${nlohmann_json_INCLUDE_DIRS}
)
target_link_libraries(voice_control_node PRIVATE
  ${ament_index_cpp_TARGETS}
  ${rclcpp_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${cerberus_msgs_TARGETS}
  nlohmann_json::nlohmann_json
  ${ALSA_LIBRARIES}
  # 只用纯 C API（c-api），不链 cxx-api：cxx wrapper 的 std::string config
  # 在本机 Create 时崩，C 层 POD struct 稳定（见 voice_control_node.cpp 头注）。
  "${SHERPA_ROOT}/lib/libsherpa-onnx-c-api.so"
  "${SHERPA_ROOT}/lib/libonnxruntime.so"
)
set_target_properties(voice_control_node PROPERTIES
  BUILD_RPATH "${SHERPA_ROOT}/lib"
)
# 交叉编译时 SHERPA_ROOT 指向 sysroot 路径；cerberus.sh 会把 sysroot / cross
# 路径从 RUNPATH 清掉（它们上板后不存在）。sherpa 的 .so 在板端固定装在
# /root/.local/...，所以交叉产物直接写板端路径，避免部署后 “libsherpa-onnx-c-api.so
# not found”。
if(CMAKE_CROSSCOMPILING)
  set_target_properties(voice_control_node PROPERTIES
    INSTALL_RPATH "/root/.local/lib/python3.10/site-packages/sherpa_onnx/lib"
  )
else()
  set_target_properties(voice_control_node PROPERTIES
    INSTALL_RPATH "${SHERPA_ROOT}/lib"
  )
endif()
install(TARGETS voice_control_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING PATTERN "*.py")
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
  FILES_MATCHING PATTERN "*.yaml")
# 应答提示音（唤醒播「在的」）：节点按 share/cerberus_voice_cpp/media/ 解析相对路径
install(DIRECTORY media/
  DESTINATION share/${PROJECT_NAME}/media
  FILES_MATCHING PATTERN "*.wav")

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
