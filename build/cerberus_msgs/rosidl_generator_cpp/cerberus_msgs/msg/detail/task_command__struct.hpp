// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from cerberus_msgs:msg/TaskCommand.idl
// generated code does not contain a copyright notice

#ifndef CERBERUS_MSGS__MSG__DETAIL__TASK_COMMAND__STRUCT_HPP_
#define CERBERUS_MSGS__MSG__DETAIL__TASK_COMMAND__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__cerberus_msgs__msg__TaskCommand __attribute__((deprecated))
#else
# define DEPRECATED__cerberus_msgs__msg__TaskCommand __declspec(deprecated)
#endif

namespace cerberus_msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct TaskCommand_
{
  using Type = TaskCommand_<ContainerAllocator>;

  explicit TaskCommand_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->task_id = "";
      this->command_type = "";
      this->target_location = "";
      this->order_id = "";
      this->payload = "";
    }
  }

  explicit TaskCommand_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    task_id(_alloc),
    command_type(_alloc),
    target_location(_alloc),
    order_id(_alloc),
    payload(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->task_id = "";
      this->command_type = "";
      this->target_location = "";
      this->order_id = "";
      this->payload = "";
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _task_id_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _task_id_type task_id;
  using _command_type_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _command_type_type command_type;
  using _target_location_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _target_location_type target_location;
  using _order_id_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _order_id_type order_id;
  using _payload_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _payload_type payload;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__task_id(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->task_id = _arg;
    return *this;
  }
  Type & set__command_type(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->command_type = _arg;
    return *this;
  }
  Type & set__target_location(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->target_location = _arg;
    return *this;
  }
  Type & set__order_id(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->order_id = _arg;
    return *this;
  }
  Type & set__payload(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->payload = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    cerberus_msgs::msg::TaskCommand_<ContainerAllocator> *;
  using ConstRawPtr =
    const cerberus_msgs::msg::TaskCommand_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<cerberus_msgs::msg::TaskCommand_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<cerberus_msgs::msg::TaskCommand_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      cerberus_msgs::msg::TaskCommand_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<cerberus_msgs::msg::TaskCommand_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      cerberus_msgs::msg::TaskCommand_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<cerberus_msgs::msg::TaskCommand_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<cerberus_msgs::msg::TaskCommand_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<cerberus_msgs::msg::TaskCommand_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__cerberus_msgs__msg__TaskCommand
    std::shared_ptr<cerberus_msgs::msg::TaskCommand_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__cerberus_msgs__msg__TaskCommand
    std::shared_ptr<cerberus_msgs::msg::TaskCommand_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const TaskCommand_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->task_id != other.task_id) {
      return false;
    }
    if (this->command_type != other.command_type) {
      return false;
    }
    if (this->target_location != other.target_location) {
      return false;
    }
    if (this->order_id != other.order_id) {
      return false;
    }
    if (this->payload != other.payload) {
      return false;
    }
    return true;
  }
  bool operator!=(const TaskCommand_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct TaskCommand_

// alias to use template instance with default allocator
using TaskCommand =
  cerberus_msgs::msg::TaskCommand_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace cerberus_msgs

#endif  // CERBERUS_MSGS__MSG__DETAIL__TASK_COMMAND__STRUCT_HPP_
