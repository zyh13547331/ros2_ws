// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from cerberus_msgs:msg/DetectionArray.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__MSG__DETAIL__DETECTION_ARRAY__BUILDER_HPP_
#define CERBERUS_MSGS__MSG__DETAIL__DETECTION_ARRAY__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "cerberus_msgs/msg/detail/detection_array__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace cerberus_msgs
{

namespace msg
{

namespace builder
{

class Init_DetectionArray_detections
{
public:
  explicit Init_DetectionArray_detections(::cerberus_msgs::msg::DetectionArray & msg)
  : msg_(msg)
  {}
  ::cerberus_msgs::msg::DetectionArray detections(::cerberus_msgs::msg::DetectionArray::_detections_type arg)
  {
    msg_.detections = std::move(arg);
    return std::move(msg_);
  }

private:
  ::cerberus_msgs::msg::DetectionArray msg_;
};

class Init_DetectionArray_header
{
public:
  Init_DetectionArray_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_DetectionArray_detections header(::cerberus_msgs::msg::DetectionArray::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_DetectionArray_detections(msg_);
  }

private:
  ::cerberus_msgs::msg::DetectionArray msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::cerberus_msgs::msg::DetectionArray>()
{
  return cerberus_msgs::msg::builder::Init_DetectionArray_header();
}

}  // namespace cerberus_msgs

#endif  // CERBERUS_MSGS__MSG__DETAIL__DETECTION_ARRAY__BUILDER_HPP_
