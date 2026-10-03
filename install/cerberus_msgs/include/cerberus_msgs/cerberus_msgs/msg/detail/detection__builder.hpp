// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from cerberus_msgs:msg/Detection.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__MSG__DETAIL__DETECTION__BUILDER_HPP_
#define CERBERUS_MSGS__MSG__DETAIL__DETECTION__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "cerberus_msgs/msg/detail/detection__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace cerberus_msgs
{

namespace msg
{

namespace builder
{

class Init_Detection_y_max
{
public:
  explicit Init_Detection_y_max(::cerberus_msgs::msg::Detection & msg)
  : msg_(msg)
  {}
  ::cerberus_msgs::msg::Detection y_max(::cerberus_msgs::msg::Detection::_y_max_type arg)
  {
    msg_.y_max = std::move(arg);
    return std::move(msg_);
  }

private:
  ::cerberus_msgs::msg::Detection msg_;
};

class Init_Detection_x_max
{
public:
  explicit Init_Detection_x_max(::cerberus_msgs::msg::Detection & msg)
  : msg_(msg)
  {}
  Init_Detection_y_max x_max(::cerberus_msgs::msg::Detection::_x_max_type arg)
  {
    msg_.x_max = std::move(arg);
    return Init_Detection_y_max(msg_);
  }

private:
  ::cerberus_msgs::msg::Detection msg_;
};

class Init_Detection_y_min
{
public:
  explicit Init_Detection_y_min(::cerberus_msgs::msg::Detection & msg)
  : msg_(msg)
  {}
  Init_Detection_x_max y_min(::cerberus_msgs::msg::Detection::_y_min_type arg)
  {
    msg_.y_min = std::move(arg);
    return Init_Detection_x_max(msg_);
  }

private:
  ::cerberus_msgs::msg::Detection msg_;
};

class Init_Detection_x_min
{
public:
  explicit Init_Detection_x_min(::cerberus_msgs::msg::Detection & msg)
  : msg_(msg)
  {}
  Init_Detection_y_min x_min(::cerberus_msgs::msg::Detection::_x_min_type arg)
  {
    msg_.x_min = std::move(arg);
    return Init_Detection_y_min(msg_);
  }

private:
  ::cerberus_msgs::msg::Detection msg_;
};

class Init_Detection_confidence
{
public:
  explicit Init_Detection_confidence(::cerberus_msgs::msg::Detection & msg)
  : msg_(msg)
  {}
  Init_Detection_x_min confidence(::cerberus_msgs::msg::Detection::_confidence_type arg)
  {
    msg_.confidence = std::move(arg);
    return Init_Detection_x_min(msg_);
  }

private:
  ::cerberus_msgs::msg::Detection msg_;
};

class Init_Detection_class_name
{
public:
  explicit Init_Detection_class_name(::cerberus_msgs::msg::Detection & msg)
  : msg_(msg)
  {}
  Init_Detection_confidence class_name(::cerberus_msgs::msg::Detection::_class_name_type arg)
  {
    msg_.class_name = std::move(arg);
    return Init_Detection_confidence(msg_);
  }

private:
  ::cerberus_msgs::msg::Detection msg_;
};

class Init_Detection_class_id
{
public:
  Init_Detection_class_id()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Detection_class_name class_id(::cerberus_msgs::msg::Detection::_class_id_type arg)
  {
    msg_.class_id = std::move(arg);
    return Init_Detection_class_name(msg_);
  }

private:
  ::cerberus_msgs::msg::Detection msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::cerberus_msgs::msg::Detection>()
{
  return cerberus_msgs::msg::builder::Init_Detection_class_id();
}

}  // namespace cerberus_msgs

#endif  // CERBERUS_MSGS__MSG__DETAIL__DETECTION__BUILDER_HPP_
