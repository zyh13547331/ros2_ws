// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from cerberus_msgs:srv/VerifyCode.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__SRV__DETAIL__VERIFY_CODE__STRUCT_HPP_
#define CERBERUS_MSGS__SRV__DETAIL__VERIFY_CODE__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__cerberus_msgs__srv__VerifyCode_Request __attribute__((deprecated))
#else
# define DEPRECATED__cerberus_msgs__srv__VerifyCode_Request __declspec(deprecated)
#endif

namespace cerberus_msgs
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct VerifyCode_Request_
{
  using Type = VerifyCode_Request_<ContainerAllocator>;

  explicit VerifyCode_Request_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->code = "";
      this->order_id = "";
    }
  }

  explicit VerifyCode_Request_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : code(_alloc),
    order_id(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->code = "";
      this->order_id = "";
    }
  }

  // field types and members
  using _code_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _code_type code;
  using _order_id_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _order_id_type order_id;

  // setters for named parameter idiom
  Type & set__code(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->code = _arg;
    return *this;
  }
  Type & set__order_id(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->order_id = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    cerberus_msgs::srv::VerifyCode_Request_<ContainerAllocator> *;
  using ConstRawPtr =
    const cerberus_msgs::srv::VerifyCode_Request_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<cerberus_msgs::srv::VerifyCode_Request_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<cerberus_msgs::srv::VerifyCode_Request_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      cerberus_msgs::srv::VerifyCode_Request_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<cerberus_msgs::srv::VerifyCode_Request_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      cerberus_msgs::srv::VerifyCode_Request_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<cerberus_msgs::srv::VerifyCode_Request_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<cerberus_msgs::srv::VerifyCode_Request_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<cerberus_msgs::srv::VerifyCode_Request_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__cerberus_msgs__srv__VerifyCode_Request
    std::shared_ptr<cerberus_msgs::srv::VerifyCode_Request_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__cerberus_msgs__srv__VerifyCode_Request
    std::shared_ptr<cerberus_msgs::srv::VerifyCode_Request_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const VerifyCode_Request_ & other) const
  {
    if (this->code != other.code) {
      return false;
    }
    if (this->order_id != other.order_id) {
      return false;
    }
    return true;
  }
  bool operator!=(const VerifyCode_Request_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct VerifyCode_Request_

// alias to use template instance with default allocator
using VerifyCode_Request =
  cerberus_msgs::srv::VerifyCode_Request_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace cerberus_msgs


#ifndef _WIN32
# define DEPRECATED__cerberus_msgs__srv__VerifyCode_Response __attribute__((deprecated))
#else
# define DEPRECATED__cerberus_msgs__srv__VerifyCode_Response __declspec(deprecated)
#endif

namespace cerberus_msgs
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct VerifyCode_Response_
{
  using Type = VerifyCode_Response_<ContainerAllocator>;

  explicit VerifyCode_Response_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->success = false;
      this->message = "";
    }
  }

  explicit VerifyCode_Response_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : message(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->success = false;
      this->message = "";
    }
  }

  // field types and members
  using _success_type =
    bool;
  _success_type success;
  using _message_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _message_type message;

  // setters for named parameter idiom
  Type & set__success(
    const bool & _arg)
  {
    this->success = _arg;
    return *this;
  }
  Type & set__message(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->message = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    cerberus_msgs::srv::VerifyCode_Response_<ContainerAllocator> *;
  using ConstRawPtr =
    const cerberus_msgs::srv::VerifyCode_Response_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<cerberus_msgs::srv::VerifyCode_Response_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<cerberus_msgs::srv::VerifyCode_Response_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      cerberus_msgs::srv::VerifyCode_Response_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<cerberus_msgs::srv::VerifyCode_Response_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      cerberus_msgs::srv::VerifyCode_Response_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<cerberus_msgs::srv::VerifyCode_Response_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<cerberus_msgs::srv::VerifyCode_Response_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<cerberus_msgs::srv::VerifyCode_Response_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__cerberus_msgs__srv__VerifyCode_Response
    std::shared_ptr<cerberus_msgs::srv::VerifyCode_Response_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__cerberus_msgs__srv__VerifyCode_Response
    std::shared_ptr<cerberus_msgs::srv::VerifyCode_Response_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const VerifyCode_Response_ & other) const
  {
    if (this->success != other.success) {
      return false;
    }
    if (this->message != other.message) {
      return false;
    }
    return true;
  }
  bool operator!=(const VerifyCode_Response_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct VerifyCode_Response_

// alias to use template instance with default allocator
using VerifyCode_Response =
  cerberus_msgs::srv::VerifyCode_Response_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace cerberus_msgs

namespace cerberus_msgs
{

namespace srv
{

struct VerifyCode
{
  using Request = cerberus_msgs::srv::VerifyCode_Request;
  using Response = cerberus_msgs::srv::VerifyCode_Response;
};

}  // namespace srv

}  // namespace cerberus_msgs

#endif  // CERBERUS_MSGS__SRV__DETAIL__VERIFY_CODE__STRUCT_HPP_
