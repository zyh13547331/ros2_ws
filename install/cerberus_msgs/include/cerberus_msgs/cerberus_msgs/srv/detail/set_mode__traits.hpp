// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from cerberus_msgs:srv/SetMode.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__SRV__DETAIL__SET_MODE__TRAITS_HPP_
#define CERBERUS_MSGS__SRV__DETAIL__SET_MODE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "cerberus_msgs/srv/detail/set_mode__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace cerberus_msgs
{

namespace srv
{

inline void to_flow_style_yaml(
  const SetMode_Request & msg,
  std::ostream & out)
{
  out << "{";
  // member: mode
  {
    out << "mode: ";
    rosidl_generator_traits::value_to_yaml(msg.mode, out);
    out << ", ";
  }

  // member: vision_enabled
  {
    out << "vision_enabled: ";
    rosidl_generator_traits::value_to_yaml(msg.vision_enabled, out);
    out << ", ";
  }

  // member: enable_classes
  {
    if (msg.enable_classes.size() == 0) {
      out << "enable_classes: []";
    } else {
      out << "enable_classes: [";
      size_t pending_items = msg.enable_classes.size();
      for (auto item : msg.enable_classes) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const SetMode_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: mode
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "mode: ";
    rosidl_generator_traits::value_to_yaml(msg.mode, out);
    out << "\n";
  }

  // member: vision_enabled
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "vision_enabled: ";
    rosidl_generator_traits::value_to_yaml(msg.vision_enabled, out);
    out << "\n";
  }

  // member: enable_classes
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.enable_classes.size() == 0) {
      out << "enable_classes: []\n";
    } else {
      out << "enable_classes:\n";
      for (auto item : msg.enable_classes) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const SetMode_Request & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace srv

}  // namespace cerberus_msgs

namespace rosidl_generator_traits
{

[[deprecated("use cerberus_msgs::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const cerberus_msgs::srv::SetMode_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  cerberus_msgs::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use cerberus_msgs::srv::to_yaml() instead")]]
inline std::string to_yaml(const cerberus_msgs::srv::SetMode_Request & msg)
{
  return cerberus_msgs::srv::to_yaml(msg);
}

template<>
inline const char * data_type<cerberus_msgs::srv::SetMode_Request>()
{
  return "cerberus_msgs::srv::SetMode_Request";
}

template<>
inline const char * name<cerberus_msgs::srv::SetMode_Request>()
{
  return "cerberus_msgs/srv/SetMode_Request";
}

template<>
struct has_fixed_size<cerberus_msgs::srv::SetMode_Request>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<cerberus_msgs::srv::SetMode_Request>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<cerberus_msgs::srv::SetMode_Request>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace cerberus_msgs
{

namespace srv
{

inline void to_flow_style_yaml(
  const SetMode_Response & msg,
  std::ostream & out)
{
  out << "{";
  // member: success
  {
    out << "success: ";
    rosidl_generator_traits::value_to_yaml(msg.success, out);
    out << ", ";
  }

  // member: message
  {
    out << "message: ";
    rosidl_generator_traits::value_to_yaml(msg.message, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const SetMode_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: success
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "success: ";
    rosidl_generator_traits::value_to_yaml(msg.success, out);
    out << "\n";
  }

  // member: message
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "message: ";
    rosidl_generator_traits::value_to_yaml(msg.message, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const SetMode_Response & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace srv

}  // namespace cerberus_msgs

namespace rosidl_generator_traits
{

[[deprecated("use cerberus_msgs::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const cerberus_msgs::srv::SetMode_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  cerberus_msgs::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use cerberus_msgs::srv::to_yaml() instead")]]
inline std::string to_yaml(const cerberus_msgs::srv::SetMode_Response & msg)
{
  return cerberus_msgs::srv::to_yaml(msg);
}

template<>
inline const char * data_type<cerberus_msgs::srv::SetMode_Response>()
{
  return "cerberus_msgs::srv::SetMode_Response";
}

template<>
inline const char * name<cerberus_msgs::srv::SetMode_Response>()
{
  return "cerberus_msgs/srv/SetMode_Response";
}

template<>
struct has_fixed_size<cerberus_msgs::srv::SetMode_Response>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<cerberus_msgs::srv::SetMode_Response>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<cerberus_msgs::srv::SetMode_Response>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<cerberus_msgs::srv::SetMode>()
{
  return "cerberus_msgs::srv::SetMode";
}

template<>
inline const char * name<cerberus_msgs::srv::SetMode>()
{
  return "cerberus_msgs/srv/SetMode";
}

template<>
struct has_fixed_size<cerberus_msgs::srv::SetMode>
  : std::integral_constant<
    bool,
    has_fixed_size<cerberus_msgs::srv::SetMode_Request>::value &&
    has_fixed_size<cerberus_msgs::srv::SetMode_Response>::value
  >
{
};

template<>
struct has_bounded_size<cerberus_msgs::srv::SetMode>
  : std::integral_constant<
    bool,
    has_bounded_size<cerberus_msgs::srv::SetMode_Request>::value &&
    has_bounded_size<cerberus_msgs::srv::SetMode_Response>::value
  >
{
};

template<>
struct is_service<cerberus_msgs::srv::SetMode>
  : std::true_type
{
};

template<>
struct is_service_request<cerberus_msgs::srv::SetMode_Request>
  : std::true_type
{
};

template<>
struct is_service_response<cerberus_msgs::srv::SetMode_Response>
  : std::true_type
{
};

}  // namespace rosidl_generator_traits

#endif  // CERBERUS_MSGS__SRV__DETAIL__SET_MODE__TRAITS_HPP_
