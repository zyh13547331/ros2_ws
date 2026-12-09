cmake_minimum_required(VERSION 3.8)
project(cerberus_vision_cpp)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cerberus_msgs REQUIRED)
find_package(Threads REQUIRED)

# RDK X5 BPU runtime (TROS). hbDNN 头文件在 /usr/include/dnn，
# libdnn.so 在 /usr/lib。这些由 hobot-dnn 系统包提供，不是 ROS 包，
# 因此用 find_path/find_library 定位，而不是 find_package。
find_path(HB_DNN_INCLUDE_DIR dnn/hb_dnn.h
  HINTS /usr/include /opt/hobot/include ENV HOBOT_SDK)
find_library(HB_DNN_LIBRARY dnn
  HINTS /usr/lib /opt/hobot/lib ENV HOBOT_SDK)
# hbDNN 只有 aarch64 版（BPU 专有）。在 x86 主机上做语法检查时编不了，
# 这里降级成 WARNING 并跳过这个包，不要 FATAL_ERROR —— 否则主机上
# `cerberus build` 全量跑不完，得一个个手动排除。
# 真正出板上产物用 `cerberus cross`（sysroot 里有 hbDNN），照常编译。
if(NOT HB_DNN_INCLUDE_DIR OR NOT HB_DNN_LIBRARY)
  message(WARNING
    "跳过 cerberus_vision_cpp：本机没有 hbDNN（RDK X5 专有，仅 aarch64）。"
    "板上产物请用 cerberus cross cerberus_vision_cpp。")
  return()
endif()

add_executable(vision_node
  src/main.cpp
  src/vision_node.cpp
  src/nv12_preprocessor.cpp
  src/bpu_inferencer.cpp
  src/yolo_postprocessor.cpp
  src/v4l2_camera.cpp
)
target_include_directories(vision_node PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${HB_DNN_INCLUDE_DIR}"
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(vision_node
  "${HB_DNN_LIBRARY}"
  ${OpenCV_LIBS}
  Threads::Threads
  dl
)
ament_target_dependencies(vision_node
  ament_index_cpp
  cv_bridge
  rclcpp
  sensor_msgs
  cerberus_msgs
)

# 语义障碍投影节点（2026-11-23 从 Python 移植为 C++）：每帧在检测框 ROI 里
# 反投影/分位数/TF，numpy 全在 GIL 里跑是板子 CPU 大头。可执行名保持
# semantic_projection_node 不变，launch/yaml 无需改动；
# 旧 Python 版已归档到 scripts/_archive/semantic_projection_node.py。
add_executable(semantic_projection_node
  src/semantic_projection_node.cpp
)
target_include_directories(semantic_projection_node PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(semantic_projection_node
  ${OpenCV_LIBS}
)
ament_target_dependencies(semantic_projection_node
  cv_bridge
  rclcpp
  sensor_msgs
  std_msgs
  geometry_msgs
  tf2
  tf2_ros
  cerberus_msgs
)

# ByteTrack 跟踪节点（2026-11 从 Python 移植为 C++）。
# 原实现依赖 pip 包 supervision，每帧在 numpy + GIL 里做关联，空转 6.9% CPU。
# 关联算法（卡尔曼 + 两阶段匈牙利匹配）在本包内独立实现，已与 supervision
# 0.22.0 做过 60 帧逐帧 track_id 对拍（完全一致）。
# 可执行名保持 byte_tracker_node 不变，launch / yaml 无需改动。
add_executable(byte_tracker_node
  src/byte_tracker_main.cpp
  src/byte_tracker_node.cpp
  src/byte_track.cpp
  src/kalman_filter.cpp
)
target_include_directories(byte_tracker_node PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
ament_target_dependencies(byte_tracker_node
  rclcpp
  std_msgs
  cerberus_msgs
)

# 深度相机低处障碍方案的性能基准节点（2026-12-09）。
# 只在板上手动跑，不装进 launch。测两种方案在真实深度图上的开销：
#   方案A 高度裁剪点云 / 方案B 2.5D 栅格
# 测完用真实数字决定上哪一个，不靠估算。
# 用 ROS2 run cerberus_vision_cpp depth_bench_node 调用。
add_executable(depth_bench_node
  src/depth_bench.cpp
)
target_include_directories(depth_bench_node PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(depth_bench_node
  ${OpenCV_LIBS}
  ${EIGEN3_LIBRARIES}
  ${OpenCV_LIBS}
)
ament_target_dependencies(depth_bench_node
  cv_bridge
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
)

install(TARGETS vision_node semantic_projection_node byte_tracker_node
  DESTINATION lib/${PROJECT_NAME})
# 基准节点只在需要时手动装/跑，但装上无妨（不占 CPU，不订阅就没开销）
install(TARGETS depth_bench_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING PATTERN "*.py")
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
  FILES_MATCHING PATTERN "*.yaml")
install(FILES models/yolo11n.bin DESTINATION share/${PROJECT_NAME}/models)

ament_package()
