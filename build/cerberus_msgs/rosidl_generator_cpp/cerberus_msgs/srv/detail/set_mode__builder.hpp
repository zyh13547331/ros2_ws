// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from cerberus_msgs:srv/SetMode.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__SRV__DETAIL__SET_MODE__BUILDER_HPP_
#define CERBERUS_MSGS__SRV__DETAIL__SET_MODE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "cerberus_msgs/srv/detail/set_mode__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace cerberus_msgs
{

namespace srv
{

namespace builder
{

class Init_SetMode_Request_enable_classes
{
public:
  explicit Init_SetMode_Request_enable_classes(::cerberus_msgs::srv::SetMode_Request & msg)
  : msg_(msg)
  {}
  ::cerberus_msgs::srv::SetMode_Request enable_classes(::cerberus_msgs::srv::SetMode_Request::_enable_classes_type arg)
  {
    msg_.enable_classes = std::move(arg);
    return std::move(msg_);
  }

private:
  ::cerberus_msgs::srv::SetMode_Request msg_;
};

class Init_SetMode_Request_vision_enabled
{
public:
  explicit Init_SetMode_Request_vision_enabled(::cerberus_msgs::srv::SetMode_Request & msg)
  : msg_(msg)
  {}
  Init_SetMode_Request_enable_classes vision_enabled(::cerberus_msgs::srv::SetMode_Request::_vision_enabled_type arg)
  {
    msg_.vision_enabled = std::move(arg);
    return Init_SetMode_Request_enable_classes(msg_);
  }

private:
  ::cerberus_msgs::srv::SetMode_Request msg_;
};

class Init_SetMode_Request_mode
{
public:
  Init_SetMode_Request_mode()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_SetMode_Request_vision_enabled mode(::cerberus_msgs::srv::SetMode_Request::_mode_type arg)
  {
    msg_.mode = std::move(arg);
    return Init_SetMode_Request_vision_enabled(msg_);
  }

private:
  ::cerberus_msgs::srv::SetMode_Request msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::cerberus_msgs::srv::SetMode_Request>()
{
  return cerberus_msgs::srv::builder::Init_SetMode_Request_mode();
}

}  // namespace cerberus_msgs


namespace cerberus_msgs
{

namespace srv
{

namespace builder
{

class Init_SetMode_Response_message
{
public:
  explicit Init_SetMode_Response_message(::cerberus_msgs::srv::SetMode_Response & msg)
  : msg_(msg)
  {}
  ::cerberus_msgs::srv::SetMode_Response message(::cerberus_msgs::srv::SetMode_Response::_message_type arg)
  {
    msg_.message = std::move(arg);
    return std::move(msg_);
  }

private:
  ::cerberus_msgs::srv::SetMode_Response msg_;
};

class Init_SetMode_Response_success
{
public:
  Init_SetMode_Response_success()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_SetMode_Response_message success(::cerberus_msgs::srv::SetMode_Response::_success_type arg)
  {
    msg_.success = std::move(arg);
    return Init_SetMode_Response_message(msg_);
  }

private:
  ::cerberus_msgs::srv::SetMode_Response msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::cerberus_msgs::srv::SetMode_Response>()
{
  return cerberus_msgs::srv::builder::Init_SetMode_Response_success();
}

}  // namespace cerberus_msgs

#endif  // CERBERUS_MSGS__SRV__DETAIL__SET_MODE__BUILDER_HPP_
