cmake_minimum_required(VERSION 3.8)
project(cerberus_video_cpp)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)

# cpp-httplib 不是 ROS 包；头文件在 /usr/include，库可选（头文件-only 也能用）
find_path(HTTPLIB_INCLUDE_DIR httplib.h HINTS /usr/include /usr/local/include)
find_library(HTTPLIB_LIBRARY NAMES cpp-httplib httplib
  HINTS /usr/lib /usr/lib/aarch64-linux-gnu /usr/local/lib)
if(NOT HTTPLIB_INCLUDE_DIR)
  message(FATAL_ERROR "Missing httplib.h. Install: apt-get install -y libcpp-httplib-dev")
endif()

add_executable(mjpeg_relay src/mjpeg_relay.cpp)
target_include_directories(mjpeg_relay PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${HTTPLIB_INCLUDE_DIR}"
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(mjpeg_relay ${OpenCV_LIBS})
if(HTTPLIB_LIBRARY)
  target_link_libraries(mjpeg_relay "${HTTPLIB_LIBRARY}")
endif()
ament_target_dependencies(mjpeg_relay rclcpp sensor_msgs)

install(TARGETS mjpeg_relay DESTINATION lib/${PROJECT_NAME})

ament_package()
