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

if(DEFINED ENV{ASCEND_HOME_PATH} AND
   EXISTS "$ENV{ASCEND_HOME_PATH}/runtime/include/acl/acl.h")
  set(ASCEND_ROOT "$ENV{ASCEND_HOME_PATH}")
else()
  set(ASCEND_ROOT "/usr/local/Ascend/ascend-toolkit/latest")
endif()

if(DEFINED ENV{ACLLITE_ROOT} AND EXISTS "$ENV{ACLLITE_ROOT}/Common/Common.h")
  set(ACLLITE_ROOT "$ENV{ACLLITE_ROOT}")
else()
  set(ACLLITE_ROOT "$ENV{HOME}/ACLLite")
endif()
find_path(ACLLITE_COMMON_INCLUDE Common.h
  HINTS "${ACLLITE_ROOT}/Common")
find_path(ACLLITE_DVPP_INCLUDE ImageProc.h
  HINTS "${ACLLITE_ROOT}/DVPPLite/include")
find_path(ACLLITE_MODEL_INCLUDE ModelProc.h
  HINTS "${ACLLITE_ROOT}/OMExecute/include")
find_library(ACLLITE_COMMON_LIBRARY acllite_common
  HINTS "${ACLLITE_ROOT}/Common/build")
find_library(ACLLITE_DVPP_LIBRARY acllite_dvpp_lite
  HINTS "${ACLLITE_ROOT}/DVPPLite/build")
find_library(ACLLITE_MODEL_LIBRARY acllite_om_execute
  HINTS "${ACLLITE_ROOT}/OMExecute/build")
find_path(ASCEND_INCLUDE_DIR acl/acl.h
  HINTS "${ASCEND_ROOT}/runtime/include" "${ASCEND_ROOT}/include")
find_library(ASCENDCL_LIBRARY ascendcl
  HINTS "${ASCEND_ROOT}/lib64" "${ASCEND_ROOT}/runtime/lib64"
        "${ASCEND_ROOT}/aarch64-linux/runtime/lib64/stub")
find_library(ACL_DVPP_LIBRARY acl_dvpp
  HINTS "${ASCEND_ROOT}/lib64" "${ASCEND_ROOT}/runtime/lib64"
        "${ASCEND_ROOT}/aarch64-linux/runtime/lib64/stub")

foreach(required_item
    ACLLITE_COMMON_INCLUDE ACLLITE_DVPP_INCLUDE ACLLITE_MODEL_INCLUDE
    ACLLITE_COMMON_LIBRARY ACLLITE_DVPP_LIBRARY ACLLITE_MODEL_LIBRARY
    ASCEND_INCLUDE_DIR ASCENDCL_LIBRARY ACL_DVPP_LIBRARY)
  if(NOT ${required_item})
    message(FATAL_ERROR
      "Missing ${required_item}. Install ACLLite and Ascend CANN, or set "
      "ASCEND_HOME_PATH / HOME accordingly.")
  endif()
endforeach()

add_executable(vision_node
  src/main.cpp
  src/vision_node.cpp
  src/dvpp_preprocessor.cpp
  src/v4l2_camera.cpp
  src/yolov5_postprocessor.cpp
)
target_compile_definitions(vision_node PRIVATE ENABLE_DVPP_INTERFACE)
target_include_directories(vision_node PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${ACLLITE_COMMON_INCLUDE}"
  "${ACLLITE_DVPP_INCLUDE}"
  "${ACLLITE_MODEL_INCLUDE}"
  "${ASCEND_INCLUDE_DIR}"
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(vision_node
  "${ACLLITE_DVPP_LIBRARY}"
  "${ACLLITE_MODEL_LIBRARY}"
  "${ACLLITE_COMMON_LIBRARY}"
  "${ASCENDCL_LIBRARY}"
  "${ACL_DVPP_LIBRARY}"
  ${OpenCV_LIBS}
  Threads::Threads
  dl
)
target_link_options(vision_node PRIVATE "LINKER:--disable-new-dtags")
ament_target_dependencies(vision_node
  ament_index_cpp
  cv_bridge
  rclcpp
  sensor_msgs
  cerberus_msgs
)

set_target_properties(vision_node PROPERTIES
  BUILD_RPATH
    "${ACLLITE_ROOT}/Common/build;${ACLLITE_ROOT}/DVPPLite/build;${ACLLITE_ROOT}/OMExecute/build;${ASCEND_ROOT}/lib64;${ASCEND_ROOT}/runtime/lib64"
  INSTALL_RPATH
    "${ACLLITE_ROOT}/Common/build;${ACLLITE_ROOT}/DVPPLite/build;${ACLLITE_ROOT}/OMExecute/build;${ASCEND_ROOT}/lib64;${ASCEND_ROOT}/runtime/lib64"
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
install(FILES models/yolov5s.om DESTINATION share/${PROJECT_NAME}/models)

ament_package()
