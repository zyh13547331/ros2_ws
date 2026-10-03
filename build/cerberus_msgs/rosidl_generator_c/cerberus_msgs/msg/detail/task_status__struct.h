// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from cerberus_msgs:msg/TaskStatus.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__MSG__DETAIL__TASK_STATUS__STRUCT_H_
#define CERBERUS_MSGS__MSG__DETAIL__TASK_STATUS__STRUCT_H_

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
// Member 'state'
// Member 'message'
#include "rosidl_runtime_c/string.h"
// Member 'current_pose'
#include "geometry_msgs/msg/detail/pose__struct.h"

/// Struct defined in msg/TaskStatus in the package cerberus_msgs.
/**
  * 状态更新时间和位姿参考坐标系
 */
typedef struct cerberus_msgs__msg__TaskStatus
{
  std_msgs__msg__Header header;
  /// 对应的任务编号
  rosidl_runtime_c__String task_id;
  /// 任务当前状态
  rosidl_runtime_c__String state;
  /// 任务进度，范围为 0.0 到 1.0
  float progress;
  /// 状态说明或失败原因
  rosidl_runtime_c__String message;
  /// 机器人当前位姿，坐标系由 header.frame_id 指定
  geometry_msgs__msg__Pose current_pose;
} cerberus_msgs__msg__TaskStatus;

// Struct for a sequence of cerberus_msgs__msg__TaskStatus.
typedef struct cerberus_msgs__msg__TaskStatus__Sequence
{
  cerberus_msgs__msg__TaskStatus * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} cerberus_msgs__msg__TaskStatus__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // CERBERUS_MSGS__MSG__DETAIL__TASK_STATUS__STRUCT_H_
