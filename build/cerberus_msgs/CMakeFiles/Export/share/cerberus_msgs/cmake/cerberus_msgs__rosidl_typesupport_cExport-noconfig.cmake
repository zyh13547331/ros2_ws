#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "cerberus_msgs::cerberus_msgs__rosidl_typesupport_c" for configuration ""
set_property(TARGET cerberus_msgs::cerberus_msgs__rosidl_typesupport_c APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(cerberus_msgs::cerberus_msgs__rosidl_typesupport_c PROPERTIES
  IMPORTED_LINK_DEPENDENT_LIBRARIES_NOCONFIG "rosidl_runtime_c::rosidl_runtime_c;rosidl_typesupport_c::rosidl_typesupport_c"
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libcerberus_msgs__rosidl_typesupport_c.so"
  IMPORTED_SONAME_NOCONFIG "libcerberus_msgs__rosidl_typesupport_c.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS cerberus_msgs::cerberus_msgs__rosidl_typesupport_c )
list(APPEND _IMPORT_CHECK_FILES_FOR_cerberus_msgs::cerberus_msgs__rosidl_typesupport_c "${_IMPORT_PREFIX}/lib/libcerberus_msgs__rosidl_typesupport_c.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
