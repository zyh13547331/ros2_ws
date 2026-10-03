# generated from rosidl_cmake/cmake/rosidl_cmake_aggregate_target-extras.cmake.in

# Create a convenience aggregate target cerberus_msgs::cerberus_msgs
# that links all generated interface targets, so downstream packages can use
# a single modern CMake target name instead of ${cerberus_msgs_TARGETS}.
if(cerberus_msgs_TARGETS AND NOT TARGET cerberus_msgs::cerberus_msgs)
  add_library(cerberus_msgs::cerberus_msgs INTERFACE IMPORTED)
  set_target_properties(cerberus_msgs::cerberus_msgs PROPERTIES
    INTERFACE_LINK_LIBRARIES "${cerberus_msgs_TARGETS}")
endif()
