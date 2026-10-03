// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from cerberus_msgs:msg/TaskStatus.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__MSG__DETAIL__TASK_STATUS__BUILDER_HPP_
#define CERBERUS_MSGS__MSG__DETAIL__TASK_STATUS__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "cerberus_msgs/msg/detail/task_status__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace cerberus_msgs
{

namespace msg
{

namespace builder
{

class Init_TaskStatus_current_pose
{
public:
  explicit Init_TaskStatus_current_pose(::cerberus_msgs::msg::TaskStatus & msg)
  : msg_(msg)
  {}
  ::cerberus_msgs::msg::TaskStatus current_pose(::cerberus_msgs::msg::TaskStatus::_current_pose_type arg)
  {
    msg_.current_pose = std::move(arg);
    return std::move(msg_);
  }

private:
  ::cerberus_msgs::msg::TaskStatus msg_;
};

class Init_TaskStatus_message
{
public:
  explicit Init_TaskStatus_message(::cerberus_msgs::msg::TaskStatus & msg)
  : msg_(msg)
  {}
  Init_TaskStatus_current_pose message(::cerberus_msgs::msg::TaskStatus::_message_type arg)
  {
    msg_.message = std::move(arg);
    return Init_TaskStatus_current_pose(msg_);
  }

private:
  ::cerberus_msgs::msg::TaskStatus msg_;
};

class Init_TaskStatus_progress
{
public:
  explicit Init_TaskStatus_progress(::cerberus_msgs::msg::TaskStatus & msg)
  : msg_(msg)
  {}
  Init_TaskStatus_message progress(::cerberus_msgs::msg::TaskStatus::_progress_type arg)
  {
    msg_.progress = std::move(arg);
    return Init_TaskStatus_message(msg_);
  }

private:
  ::cerberus_msgs::msg::TaskStatus msg_;
};

class Init_TaskStatus_state
{
public:
  explicit Init_TaskStatus_state(::cerberus_msgs::msg::TaskStatus & msg)
  : msg_(msg)
  {}
  Init_TaskStatus_progress state(::cerberus_msgs::msg::TaskStatus::_state_type arg)
  {
    msg_.state = std::move(arg);
    return Init_TaskStatus_progress(msg_);
  }

private:
  ::cerberus_msgs::msg::TaskStatus msg_;
};

class Init_TaskStatus_task_id
{
public:
  explicit Init_TaskStatus_task_id(::cerberus_msgs::msg::TaskStatus & msg)
  : msg_(msg)
  {}
  Init_TaskStatus_state task_id(::cerberus_msgs::msg::TaskStatus::_task_id_type arg)
  {
    msg_.task_id = std::move(arg);
    return Init_TaskStatus_state(msg_);
  }

private:
  ::cerberus_msgs::msg::TaskStatus msg_;
};

class Init_TaskStatus_header
{
public:
  Init_TaskStatus_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_TaskStatus_task_id header(::cerberus_msgs::msg::TaskStatus::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_TaskStatus_task_id(msg_);
  }

private:
  ::cerberus_msgs::msg::TaskStatus msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::cerberus_msgs::msg::TaskStatus>()
{
  return cerberus_msgs::msg::builder::Init_TaskStatus_header();
}

}  // namespace cerberus_msgs

#endif  // CERBERUS_MSGS__MSG__DETAIL__TASK_STATUS__BUILDER_HPP_
