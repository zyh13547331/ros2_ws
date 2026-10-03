// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from cerberus_msgs:srv/VerifyCode.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__SRV__DETAIL__VERIFY_CODE__STRUCT_H_
#define CERBERUS_MSGS__SRV__DETAIL__VERIFY_CODE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'code'
// Member 'order_id'
#include "rosidl_runtime_c/string.h"

/// Struct defined in srv/VerifyCode in the package cerberus_msgs.
typedef struct cerberus_msgs__srv__VerifyCode_Request
{
  rosidl_runtime_c__String code;
  /// 对应的订单编号
  rosidl_runtime_c__String order_id;
} cerberus_msgs__srv__VerifyCode_Request;

// Struct for a sequence of cerberus_msgs__srv__VerifyCode_Request.
typedef struct cerberus_msgs__srv__VerifyCode_Request__Sequence
{
  cerberus_msgs__srv__VerifyCode_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} cerberus_msgs__srv__VerifyCode_Request__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'message'
// already included above
// #include "rosidl_runtime_c/string.h"

/// Struct defined in srv/VerifyCode in the package cerberus_msgs.
typedef struct cerberus_msgs__srv__VerifyCode_Response
{
  bool success;
  /// 验证结果说明
  rosidl_runtime_c__String message;
} cerberus_msgs__srv__VerifyCode_Response;

// Struct for a sequence of cerberus_msgs__srv__VerifyCode_Response.
typedef struct cerberus_msgs__srv__VerifyCode_Response__Sequence
{
  cerberus_msgs__srv__VerifyCode_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} cerberus_msgs__srv__VerifyCode_Response__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // CERBERUS_MSGS__SRV__DETAIL__VERIFY_CODE__STRUCT_H_
