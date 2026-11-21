cmake_minimum_required(VERSION 3.8)
project(cerberus_vision)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cerberus_msgs REQUIRED)
find_package(Threads REQUIRED)

# RDK X5 BPU runtime (TROS). hbDNN 头文件在 /usr/include/dnn，
# libdnn.so 在 /usr/lib。这些由 hobot-dnn 系统包提供，不是 ROS 包，
# 因此用 find_path/find_library 定位，而不是 find_package。
find_path(HB_DNN_INCLUDE_DIR dnn/hb_dnn.h
  HINTS /usr/include /opt/hobot/include ENV HOBOT_SDK)
find_library(HB_DNN_LIBRARY dnn
  HINTS /usr/lib /opt/hobot/lib ENV HOBOT_SDK)
if(NOT HB_DNN_INCLUDE_DIR OR NOT HB_DNN_LIBRARY)
  message(FATAL_ERROR
    "Missing hbDNN (dnn/hb_dnn.h and libdnn). Install the RDK X5 "
    "hobot-dnn package, or set HOBOT_SDK to its root.")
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

install(TARGETS vision_node DESTINATION lib/${PROJECT_NAME})

# 语义障碍投影节点是纯 Python，无需编译；装到 lib/${PROJECT_NAME} 下，
# `ros2 run cerberus_vision semantic_projection_node` 即可直接启动。
# RENAME 必须写：install(PROGRAMS) 默认保留源文件名，装出来会是
# semantic_projection_node.py，ros2 run 就找不到 semantic_projection_node。
# 源码仍保留 .py 后缀，方便 py_compile / IDE 识别。
install(PROGRAMS scripts/semantic_projection_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME semantic_projection_node
)
# ByteTrack 跟踪节点（纯 Python，依赖 pip 包 supervision，见脚本头部说明）。
# 同样要 RENAME：去掉 .py 才能被 ros2 run / launch 按 executable 名找到。
install(PROGRAMS scripts/byte_tracker_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME byte_tracker_node
)
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING PATTERN "*.py")
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
  FILES_MATCHING PATTERN "*.yaml")
install(FILES models/yolo11n.bin DESTINATION share/${PROJECT_NAME}/models)

ament_package()
