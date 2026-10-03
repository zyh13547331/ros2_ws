// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from cerberus_msgs:msg/TaskCommand.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__MSG__DETAIL__TASK_COMMAND__TRAITS_HPP_
#define CERBERUS_MSGS__MSG__DETAIL__TASK_COMMAND__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "cerberus_msgs/msg/detail/task_command__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace cerberus_msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const TaskCommand & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: task_id
  {
    out << "task_id: ";
    rosidl_generator_traits::value_to_yaml(msg.task_id, out);
    out << ", ";
  }

  // member: command_type
  {
    out << "command_type: ";
    rosidl_generator_traits::value_to_yaml(msg.command_type, out);
    out << ", ";
  }

  // member: target_location
  {
    out << "target_location: ";
    rosidl_generator_traits::value_to_yaml(msg.target_location, out);
    out << ", ";
  }

  // member: order_id
  {
    out << "order_id: ";
    rosidl_generator_traits::value_to_yaml(msg.order_id, out);
    out << ", ";
  }

  // member: payload
  {
    out << "payload: ";
    rosidl_generator_traits::value_to_yaml(msg.payload, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const TaskCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: header
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "header:\n";
    to_block_style_yaml(msg.header, out, indentation + 2);
  }

  // member: task_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "task_id: ";
    rosidl_generator_traits::value_to_yaml(msg.task_id, out);
    out << "\n";
  }

  // member: command_type
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "command_type: ";
    rosidl_generator_traits::value_to_yaml(msg.command_type, out);
    out << "\n";
  }

  // member: target_location
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "target_location: ";
    rosidl_generator_traits::value_to_yaml(msg.target_location, out);
    out << "\n";
  }

  // member: order_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "order_id: ";
    rosidl_generator_traits::value_to_yaml(msg.order_id, out);
    out << "\n";
  }

  // member: payload
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "payload: ";
    rosidl_generator_traits::value_to_yaml(msg.payload, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const TaskCommand & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace cerberus_msgs

namespace rosidl_generator_traits
{

[[deprecated("use cerberus_msgs::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const cerberus_msgs::msg::TaskCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  cerberus_msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use cerberus_msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const cerberus_msgs::msg::TaskCommand & msg)
{
  return cerberus_msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<cerberus_msgs::msg::TaskCommand>()
{
  return "cerberus_msgs::msg::TaskCommand";
}

template<>
inline const char * name<cerberus_msgs::msg::TaskCommand>()
{
  return "cerberus_msgs/msg/TaskCommand";
}

template<>
struct has_fixed_size<cerberus_msgs::msg::TaskCommand>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<cerberus_msgs::msg::TaskCommand>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<cerberus_msgs::msg::TaskCommand>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // CERBERUS_MSGS__MSG__DETAIL__TASK_COMMAND__TRAITS_HPP_
