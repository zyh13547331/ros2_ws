// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from cerberus_msgs:msg/TaskCommand.idl
// generated code does not contain a copyright notice
#include "cerberus_msgs/msg/detail/task_command__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `task_id`
// Member `command_type`
// Member `target_location`
// Member `order_id`
// Member `payload`
#include "rosidl_runtime_c/string_functions.h"

bool
cerberus_msgs__msg__TaskCommand__init(cerberus_msgs__msg__TaskCommand * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    cerberus_msgs__msg__TaskCommand__fini(msg);
    return false;
  }
  // task_id
  if (!rosidl_runtime_c__String__init(&msg->task_id)) {
    cerberus_msgs__msg__TaskCommand__fini(msg);
    return false;
  }
  // command_type
  if (!rosidl_runtime_c__String__init(&msg->command_type)) {
    cerberus_msgs__msg__TaskCommand__fini(msg);
    return false;
  }
  // target_location
  if (!rosidl_runtime_c__String__init(&msg->target_location)) {
    cerberus_msgs__msg__TaskCommand__fini(msg);
    return false;
  }
  // order_id
  if (!rosidl_runtime_c__String__init(&msg->order_id)) {
    cerberus_msgs__msg__TaskCommand__fini(msg);
    return false;
  }
  // payload
  if (!rosidl_runtime_c__String__init(&msg->payload)) {
    cerberus_msgs__msg__TaskCommand__fini(msg);
    return false;
  }
  return true;
}

void
cerberus_msgs__msg__TaskCommand__fini(cerberus_msgs__msg__TaskCommand * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // task_id
  rosidl_runtime_c__String__fini(&msg->task_id);
  // command_type
  rosidl_runtime_c__String__fini(&msg->command_type);
  // target_location
  rosidl_runtime_c__String__fini(&msg->target_location);
  // order_id
  rosidl_runtime_c__String__fini(&msg->order_id);
  // payload
  rosidl_runtime_c__String__fini(&msg->payload);
}

bool
cerberus_msgs__msg__TaskCommand__are_equal(const cerberus_msgs__msg__TaskCommand * lhs, const cerberus_msgs__msg__TaskCommand * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__are_equal(
      &(lhs->header), &(rhs->header)))
  {
    return false;
  }
  // task_id
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->task_id), &(rhs->task_id)))
  {
    return false;
  }
  // command_type
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->command_type), &(rhs->command_type)))
  {
    return false;
  }
  // target_location
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->target_location), &(rhs->target_location)))
  {
    return false;
  }
  // order_id
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->order_id), &(rhs->order_id)))
  {
    return false;
  }
  // payload
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->payload), &(rhs->payload)))
  {
    return false;
  }
  return true;
}

bool
cerberus_msgs__msg__TaskCommand__copy(
  const cerberus_msgs__msg__TaskCommand * input,
  cerberus_msgs__msg__TaskCommand * output)
{
  if (!input || !output) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__copy(
      &(input->header), &(output->header)))
  {
    return false;
  }
  // task_id
  if (!rosidl_runtime_c__String__copy(
      &(input->task_id), &(output->task_id)))
  {
    return false;
  }
  // command_type
  if (!rosidl_runtime_c__String__copy(
      &(input->command_type), &(output->command_type)))
  {
    return false;
  }
  // target_location
  if (!rosidl_runtime_c__String__copy(
      &(input->target_location), &(output->target_location)))
  {
    return false;
  }
  // order_id
  if (!rosidl_runtime_c__String__copy(
      &(input->order_id), &(output->order_id)))
  {
    return false;
  }
  // payload
  if (!rosidl_runtime_c__String__copy(
      &(input->payload), &(output->payload)))
  {
    return false;
  }
  return true;
}

cerberus_msgs__msg__TaskCommand *
cerberus_msgs__msg__TaskCommand__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cerberus_msgs__msg__TaskCommand * msg = (cerberus_msgs__msg__TaskCommand *)allocator.allocate(sizeof(cerberus_msgs__msg__TaskCommand), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(cerberus_msgs__msg__TaskCommand));
  bool success = cerberus_msgs__msg__TaskCommand__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
cerberus_msgs__msg__TaskCommand__destroy(cerberus_msgs__msg__TaskCommand * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    cerberus_msgs__msg__TaskCommand__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
cerberus_msgs__msg__TaskCommand__Sequence__init(cerberus_msgs__msg__TaskCommand__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cerberus_msgs__msg__TaskCommand * data = NULL;

  if (size) {
    data = (cerberus_msgs__msg__TaskCommand *)allocator.zero_allocate(size, sizeof(cerberus_msgs__msg__TaskCommand), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = cerberus_msgs__msg__TaskCommand__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        cerberus_msgs__msg__TaskCommand__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
cerberus_msgs__msg__TaskCommand__Sequence__fini(cerberus_msgs__msg__TaskCommand__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      cerberus_msgs__msg__TaskCommand__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

cerberus_msgs__msg__TaskCommand__Sequence *
cerberus_msgs__msg__TaskCommand__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cerberus_msgs__msg__TaskCommand__Sequence * array = (cerberus_msgs__msg__TaskCommand__Sequence *)allocator.allocate(sizeof(cerberus_msgs__msg__TaskCommand__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = cerberus_msgs__msg__TaskCommand__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
cerberus_msgs__msg__TaskCommand__Sequence__destroy(cerberus_msgs__msg__TaskCommand__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    cerberus_msgs__msg__TaskCommand__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
cerberus_msgs__msg__TaskCommand__Sequence__are_equal(const cerberus_msgs__msg__TaskCommand__Sequence * lhs, const cerberus_msgs__msg__TaskCommand__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!cerberus_msgs__msg__TaskCommand__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
cerberus_msgs__msg__TaskCommand__Sequence__copy(
  const cerberus_msgs__msg__TaskCommand__Sequence * input,
  cerberus_msgs__msg__TaskCommand__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(cerberus_msgs__msg__TaskCommand);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    cerberus_msgs__msg__TaskCommand * data =
      (cerberus_msgs__msg__TaskCommand *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!cerberus_msgs__msg__TaskCommand__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          cerberus_msgs__msg__TaskCommand__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!cerberus_msgs__msg__TaskCommand__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
