// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from cerberus_msgs:srv/SetMode.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__SRV__DETAIL__SET_MODE__STRUCT_H_
#define CERBERUS_MSGS__SRV__DETAIL__SET_MODE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'mode'
// Member 'enable_classes'
#include "rosidl_runtime_c/string.h"

/// Struct defined in srv/SetMode in the package cerberus_msgs.
typedef struct cerberus_msgs__srv__SetMode_Request
{
  rosidl_runtime_c__String mode;
  /// 是否启用视觉处理
  bool vision_enabled;
  /// 视觉处理需要启用的目标类别名称
  rosidl_runtime_c__String__Sequence enable_classes;
} cerberus_msgs__srv__SetMode_Request;

// Struct for a sequence of cerberus_msgs__srv__SetMode_Request.
typedef struct cerberus_msgs__srv__SetMode_Request__Sequence
{
  cerberus_msgs__srv__SetMode_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} cerberus_msgs__srv__SetMode_Request__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'message'
// already included above
// #include "rosidl_runtime_c/string.h"

/// Struct defined in srv/SetMode in the package cerberus_msgs.
typedef struct cerberus_msgs__srv__SetMode_Response
{
  bool success;
  /// 处理结果说明
  rosidl_runtime_c__String message;
} cerberus_msgs__srv__SetMode_Response;

// Struct for a sequence of cerberus_msgs__srv__SetMode_Response.
typedef struct cerberus_msgs__srv__SetMode_Response__Sequence
{
  cerberus_msgs__srv__SetMode_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} cerberus_msgs__srv__SetMode_Response__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // CERBERUS_MSGS__SRV__DETAIL__SET_MODE__STRUCT_H_
