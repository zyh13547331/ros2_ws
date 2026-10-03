// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from cerberus_msgs:srv/VerifyCode.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__SRV__DETAIL__VERIFY_CODE__TRAITS_HPP_
#define CERBERUS_MSGS__SRV__DETAIL__VERIFY_CODE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "cerberus_msgs/srv/detail/verify_code__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace cerberus_msgs
{

namespace srv
{

inline void to_flow_style_yaml(
  const VerifyCode_Request & msg,
  std::ostream & out)
{
  out << "{";
  // member: code
  {
    out << "code: ";
    rosidl_generator_traits::value_to_yaml(msg.code, out);
    out << ", ";
  }

  // member: order_id
  {
    out << "order_id: ";
    rosidl_generator_traits::value_to_yaml(msg.order_id, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const VerifyCode_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: code
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "code: ";
    rosidl_generator_traits::value_to_yaml(msg.code, out);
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
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const VerifyCode_Request & msg, bool use_flow_style = false)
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
  const cerberus_msgs::srv::VerifyCode_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  cerberus_msgs::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use cerberus_msgs::srv::to_yaml() instead")]]
inline std::string to_yaml(const cerberus_msgs::srv::VerifyCode_Request & msg)
{
  return cerberus_msgs::srv::to_yaml(msg);
}

template<>
inline const char * data_type<cerberus_msgs::srv::VerifyCode_Request>()
{
  return "cerberus_msgs::srv::VerifyCode_Request";
}

template<>
inline const char * name<cerberus_msgs::srv::VerifyCode_Request>()
{
  return "cerberus_msgs/srv/VerifyCode_Request";
}

template<>
struct has_fixed_size<cerberus_msgs::srv::VerifyCode_Request>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<cerberus_msgs::srv::VerifyCode_Request>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<cerberus_msgs::srv::VerifyCode_Request>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace cerberus_msgs
{

namespace srv
{

inline void to_flow_style_yaml(
  const VerifyCode_Response & msg,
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
  const VerifyCode_Response & msg,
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

inline std::string to_yaml(const VerifyCode_Response & msg, bool use_flow_style = false)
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
  const cerberus_msgs::srv::VerifyCode_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  cerberus_msgs::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use cerberus_msgs::srv::to_yaml() instead")]]
inline std::string to_yaml(const cerberus_msgs::srv::VerifyCode_Response & msg)
{
  return cerberus_msgs::srv::to_yaml(msg);
}

template<>
inline const char * data_type<cerberus_msgs::srv::VerifyCode_Response>()
{
  return "cerberus_msgs::srv::VerifyCode_Response";
}

template<>
inline const char * name<cerberus_msgs::srv::VerifyCode_Response>()
{
  return "cerberus_msgs/srv/VerifyCode_Response";
}

template<>
struct has_fixed_size<cerberus_msgs::srv::VerifyCode_Response>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<cerberus_msgs::srv::VerifyCode_Response>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<cerberus_msgs::srv::VerifyCode_Response>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<cerberus_msgs::srv::VerifyCode>()
{
  return "cerberus_msgs::srv::VerifyCode";
}

template<>
inline const char * name<cerberus_msgs::srv::VerifyCode>()
{
  return "cerberus_msgs/srv/VerifyCode";
}

template<>
struct has_fixed_size<cerberus_msgs::srv::VerifyCode>
  : std::integral_constant<
    bool,
    has_fixed_size<cerberus_msgs::srv::VerifyCode_Request>::value &&
    has_fixed_size<cerberus_msgs::srv::VerifyCode_Response>::value
  >
{
};

template<>
struct has_bounded_size<cerberus_msgs::srv::VerifyCode>
  : std::integral_constant<
    bool,
    has_bounded_size<cerberus_msgs::srv::VerifyCode_Request>::value &&
    has_bounded_size<cerberus_msgs::srv::VerifyCode_Response>::value
  >
{
};

template<>
struct is_service<cerberus_msgs::srv::VerifyCode>
  : std::true_type
{
};

template<>
struct is_service_request<cerberus_msgs::srv::VerifyCode_Request>
  : std::true_type
{
};

template<>
struct is_service_response<cerberus_msgs::srv::VerifyCode_Response>
  : std::true_type
{
};

}  // namespace rosidl_generator_traits

#endif  // CERBERUS_MSGS__SRV__DETAIL__VERIFY_CODE__TRAITS_HPP_
