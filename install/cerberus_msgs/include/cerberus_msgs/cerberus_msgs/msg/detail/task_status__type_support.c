// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from cerberus_msgs:msg/TaskStatus.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "cerberus_msgs/msg/detail/task_status__rosidl_typesupport_introspection_c.h"
#include "cerberus_msgs/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "cerberus_msgs/msg/detail/task_status__functions.h"
#include "cerberus_msgs/msg/detail/task_status__struct.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/header.h"
// Member `header`
#include "std_msgs/msg/detail/header__rosidl_typesupport_introspection_c.h"
// Member `task_id`
// Member `state`
// Member `message`
#include "rosidl_runtime_c/string_functions.h"
// Member `current_pose`
#include "geometry_msgs/msg/pose.h"
// Member `current_pose`
#include "geometry_msgs/msg/detail/pose__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void cerberus_msgs__msg__TaskStatus__rosidl_typesupport_introspection_c__TaskStatus_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  cerberus_msgs__msg__TaskStatus__init(message_memory);
}

void cerberus_msgs__msg__TaskStatus__rosidl_typesupport_introspection_c__TaskStatus_fini_function(void * message_memory)
{
  cerberus_msgs__msg__TaskStatus__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember cerberus_msgs__msg__TaskStatus__rosidl_typesupport_introspection_c__TaskStatus_message_member_array[6] = {
  {
    "header",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cerberus_msgs__msg__TaskStatus, header),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "task_id",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cerberus_msgs__msg__TaskStatus, task_id),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "state",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cerberus_msgs__msg__TaskStatus, state),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "progress",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cerberus_msgs__msg__TaskStatus, progress),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "message",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cerberus_msgs__msg__TaskStatus, message),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "current_pose",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cerberus_msgs__msg__TaskStatus, current_pose),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers cerberus_msgs__msg__TaskStatus__rosidl_typesupport_introspection_c__TaskStatus_message_members = {
  "cerberus_msgs__msg",  // message namespace
  "TaskStatus",  // message name
  6,  // number of fields
  sizeof(cerberus_msgs__msg__TaskStatus),
  cerberus_msgs__msg__TaskStatus__rosidl_typesupport_introspection_c__TaskStatus_message_member_array,  // message members
  cerberus_msgs__msg__TaskStatus__rosidl_typesupport_introspection_c__TaskStatus_init_function,  // function to initialize message memory (memory has to be allocated)
  cerberus_msgs__msg__TaskStatus__rosidl_typesupport_introspection_c__TaskStatus_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t cerberus_msgs__msg__TaskStatus__rosidl_typesupport_introspection_c__TaskStatus_message_type_support_handle = {
  0,
  &cerberus_msgs__msg__TaskStatus__rosidl_typesupport_introspection_c__TaskStatus_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_cerberus_msgs
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, cerberus_msgs, msg, TaskStatus)() {
  cerberus_msgs__msg__TaskStatus__rosidl_typesupport_introspection_c__TaskStatus_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, std_msgs, msg, Header)();
  cerberus_msgs__msg__TaskStatus__rosidl_typesupport_introspection_c__TaskStatus_message_member_array[5].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, geometry_msgs, msg, Pose)();
  if (!cerberus_msgs__msg__TaskStatus__rosidl_typesupport_introspection_c__TaskStatus_message_type_support_handle.typesupport_identifier) {
    cerberus_msgs__msg__TaskStatus__rosidl_typesupport_introspection_c__TaskStatus_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &cerberus_msgs__msg__TaskStatus__rosidl_typesupport_introspection_c__TaskStatus_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
