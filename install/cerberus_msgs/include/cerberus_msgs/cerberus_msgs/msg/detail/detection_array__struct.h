// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from cerberus_msgs:msg/DetectionArray.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__MSG__DETAIL__DETECTION_ARRAY__STRUCT_H_
#define CERBERUS_MSGS__MSG__DETAIL__DETECTION_ARRAY__STRUCT_H_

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
// Member 'detections'
#include "cerberus_msgs/msg/detail/detection__struct.h"

/// Struct defined in msg/DetectionArray in the package cerberus_msgs.
/**
  * 图像的时间戳和相机坐标系
 */
typedef struct cerberus_msgs__msg__DetectionArray
{
  std_msgs__msg__Header header;
  /// 该图像中的目标检测结果
  cerberus_msgs__msg__Detection__Sequence detections;
} cerberus_msgs__msg__DetectionArray;

// Struct for a sequence of cerberus_msgs__msg__DetectionArray.
typedef struct cerberus_msgs__msg__DetectionArray__Sequence
{
  cerberus_msgs__msg__DetectionArray * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} cerberus_msgs__msg__DetectionArray__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // CERBERUS_MSGS__MSG__DETAIL__DETECTION_ARRAY__STRUCT_H_
