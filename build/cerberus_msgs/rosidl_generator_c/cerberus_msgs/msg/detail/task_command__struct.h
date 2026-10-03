// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from cerberus_msgs:msg/TaskCommand.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__MSG__DETAIL__TASK_COMMAND__STRUCT_H_
#define CERBERUS_MSGS__MSG__DETAIL__TASK_COMMAND__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"
// Member 'task_id'
// Member 'command_type'
// Member 'target_location'
// Member 'order_id'
// Member 'payload'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/TaskCommand in the package cerberus_msgs.
/**
  * 命令的时间戳和参考坐标系
 */
typedef struct cerberus_msgs__msg__TaskCommand
{
  std_msgs__msg__Header header;
  /// 任务编号，用于关联任务状态
  rosidl_runtime_c__String task_id;
  /// 命令类型
  rosidl_runtime_c__String command_type;
  /// 目标地点
  rosidl_runtime_c__String target_location;
  /// 关联的订单编号
  rosidl_runtime_c__String order_id;
  /// 命令的附加参数
  rosidl_runtime_c__String payload;
} cerberus_msgs__msg__TaskCommand;

// Struct for a sequence of cerberus_msgs__msg__TaskCommand.
typedef struct cerberus_msgs__msg__TaskCommand__Sequence
{
  cerberus_msgs__msg__TaskCommand * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} cerberus_msgs__msg__TaskCommand__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // CERBERUS_MSGS__MSG__DETAIL__TASK_COMMAND__STRUCT_H_
