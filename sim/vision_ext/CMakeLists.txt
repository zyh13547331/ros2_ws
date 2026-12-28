cmake_minimum_required(VERSION 3.8)
project(cerberus_sim_vision_ext)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(Eigen3 REQUIRED)
find_package(cerberus_msgs REQUIRED)

# 只读引用 src/cerberus_vision_cpp 源码；不修改 src 任何文件。
set(VISION_SRC "${CMAKE_CURRENT_SOURCE_DIR}/../../src/cerberus_vision_cpp")

add_executable(byte_tracker_node
  ${VISION_SRC}/src/byte_tracker_main.cpp
  ${VISION_SRC}/src/byte_tracker_node.cpp
  ${VISION_SRC}/src/byte_track.cpp
  ${VISION_SRC}/src/kalman_filter.cpp
)
target_include_directories(byte_tracker_node PRIVATE
  "${VISION_SRC}/include"
)
ament_target_dependencies(byte_tracker_node
  rclcpp
  std_msgs
  cerberus_msgs
)

add_executable(semantic_projection_node
  ${VISION_SRC}/src/semantic_projection_node.cpp
)
target_include_directories(semantic_projection_node PRIVATE
  "${VISION_SRC}/include"
  ${EIGEN3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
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

install(TARGETS byte_tracker_node semantic_projection_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
