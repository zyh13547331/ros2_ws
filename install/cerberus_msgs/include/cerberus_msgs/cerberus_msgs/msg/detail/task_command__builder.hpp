// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from cerberus_msgs:msg/TaskCommand.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__MSG__DETAIL__TASK_COMMAND__BUILDER_HPP_
#define CERBERUS_MSGS__MSG__DETAIL__TASK_COMMAND__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "cerberus_msgs/msg/detail/task_command__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace cerberus_msgs
{

namespace msg
{

namespace builder
{

class Init_TaskCommand_payload
{
public:
  explicit Init_TaskCommand_payload(::cerberus_msgs::msg::TaskCommand & msg)
  : msg_(msg)
  {}
  ::cerberus_msgs::msg::TaskCommand payload(::cerberus_msgs::msg::TaskCommand::_payload_type arg)
  {
    msg_.payload = std::move(arg);
    return std::move(msg_);
  }

private:
  ::cerberus_msgs::msg::TaskCommand msg_;
};

class Init_TaskCommand_order_id
{
public:
  explicit Init_TaskCommand_order_id(::cerberus_msgs::msg::TaskCommand & msg)
  : msg_(msg)
  {}
  Init_TaskCommand_payload order_id(::cerberus_msgs::msg::TaskCommand::_order_id_type arg)
  {
    msg_.order_id = std::move(arg);
    return Init_TaskCommand_payload(msg_);
  }

private:
  ::cerberus_msgs::msg::TaskCommand msg_;
};

class Init_TaskCommand_target_location
{
public:
  explicit Init_TaskCommand_target_location(::cerberus_msgs::msg::TaskCommand & msg)
  : msg_(msg)
  {}
  Init_TaskCommand_order_id target_location(::cerberus_msgs::msg::TaskCommand::_target_location_type arg)
  {
    msg_.target_location = std::move(arg);
    return Init_TaskCommand_order_id(msg_);
  }

private:
  ::cerberus_msgs::msg::TaskCommand msg_;
};

class Init_TaskCommand_command_type
{
public:
  explicit Init_TaskCommand_command_type(::cerberus_msgs::msg::TaskCommand & msg)
  : msg_(msg)
  {}
  Init_TaskCommand_target_location command_type(::cerberus_msgs::msg::TaskCommand::_command_type_type arg)
  {
    msg_.command_type = std::move(arg);
    return Init_TaskCommand_target_location(msg_);
  }

private:
  ::cerberus_msgs::msg::TaskCommand msg_;
};

class Init_TaskCommand_task_id
{
public:
  explicit Init_TaskCommand_task_id(::cerberus_msgs::msg::TaskCommand & msg)
  : msg_(msg)
  {}
  Init_TaskCommand_command_type task_id(::cerberus_msgs::msg::TaskCommand::_task_id_type arg)
  {
    msg_.task_id = std::move(arg);
    return Init_TaskCommand_command_type(msg_);
  }

private:
  ::cerberus_msgs::msg::TaskCommand msg_;
};

class Init_TaskCommand_header
{
public:
  Init_TaskCommand_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_TaskCommand_task_id header(::cerberus_msgs::msg::TaskCommand::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_TaskCommand_task_id(msg_);
  }

private:
  ::cerberus_msgs::msg::TaskCommand msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::cerberus_msgs::msg::TaskCommand>()
{
  return cerberus_msgs::msg::builder::Init_TaskCommand_header();
}

}  // namespace cerberus_msgs

#endif  // CERBERUS_MSGS__MSG__DETAIL__TASK_COMMAND__BUILDER_HPP_
