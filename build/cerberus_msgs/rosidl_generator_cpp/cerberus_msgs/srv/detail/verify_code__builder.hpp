// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from cerberus_msgs:srv/VerifyCode.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__SRV__DETAIL__VERIFY_CODE__BUILDER_HPP_
#define CERBERUS_MSGS__SRV__DETAIL__VERIFY_CODE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "cerberus_msgs/srv/detail/verify_code__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace cerberus_msgs
{

namespace srv
{

namespace builder
{

class Init_VerifyCode_Request_order_id
{
public:
  explicit Init_VerifyCode_Request_order_id(::cerberus_msgs::srv::VerifyCode_Request & msg)
  : msg_(msg)
  {}
  ::cerberus_msgs::srv::VerifyCode_Request order_id(::cerberus_msgs::srv::VerifyCode_Request::_order_id_type arg)
  {
    msg_.order_id = std::move(arg);
    return std::move(msg_);
  }

private:
  ::cerberus_msgs::srv::VerifyCode_Request msg_;
};

class Init_VerifyCode_Request_code
{
public:
  Init_VerifyCode_Request_code()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_VerifyCode_Request_order_id code(::cerberus_msgs::srv::VerifyCode_Request::_code_type arg)
  {
    msg_.code = std::move(arg);
    return Init_VerifyCode_Request_order_id(msg_);
  }

private:
  ::cerberus_msgs::srv::VerifyCode_Request msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::cerberus_msgs::srv::VerifyCode_Request>()
{
  return cerberus_msgs::srv::builder::Init_VerifyCode_Request_code();
}

}  // namespace cerberus_msgs


namespace cerberus_msgs
{

namespace srv
{

namespace builder
{

class Init_VerifyCode_Response_message
{
public:
  explicit Init_VerifyCode_Response_message(::cerberus_msgs::srv::VerifyCode_Response & msg)
  : msg_(msg)
  {}
  ::cerberus_msgs::srv::VerifyCode_Response message(::cerberus_msgs::srv::VerifyCode_Response::_message_type arg)
  {
    msg_.message = std::move(arg);
    return std::move(msg_);
  }

private:
  ::cerberus_msgs::srv::VerifyCode_Response msg_;
};

class Init_VerifyCode_Response_success
{
public:
  Init_VerifyCode_Response_success()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_VerifyCode_Response_message success(::cerberus_msgs::srv::VerifyCode_Response::_success_type arg)
  {
    msg_.success = std::move(arg);
    return Init_VerifyCode_Response_message(msg_);
  }

private:
  ::cerberus_msgs::srv::VerifyCode_Response msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::cerberus_msgs::srv::VerifyCode_Response>()
{
  return cerberus_msgs::srv::builder::Init_VerifyCode_Response_success();
}

}  // namespace cerberus_msgs

#endif  // CERBERUS_MSGS__SRV__DETAIL__VERIFY_CODE__BUILDER_HPP_
