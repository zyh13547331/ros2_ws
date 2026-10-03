// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from cerberus_msgs:msg/Detection.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__MSG__DETAIL__DETECTION__STRUCT_H_
#define CERBERUS_MSGS__MSG__DETAIL__DETECTION__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'class_name'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/Detection in the package cerberus_msgs.
/**
  * 目标类别编号
 */
typedef struct cerberus_msgs__msg__Detection
{
  uint32_t class_id;
  /// 目标类别名称
  rosidl_runtime_c__String class_name;
  /// 目标置信度，范围为 0.0 到 1.0
  float confidence;
  /// 检测框左上角坐标，单位为像素
  float x_min;
  float y_min;
  /// 检测框右下角坐标，单位为像素
  float x_max;
  float y_max;
} cerberus_msgs__msg__Detection;

// Struct for a sequence of cerberus_msgs__msg__Detection.
typedef struct cerberus_msgs__msg__Detection__Sequence
{
  cerberus_msgs__msg__Detection * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} cerberus_msgs__msg__Detection__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // CERBERUS_MSGS__MSG__DETAIL__DETECTION__STRUCT_H_
