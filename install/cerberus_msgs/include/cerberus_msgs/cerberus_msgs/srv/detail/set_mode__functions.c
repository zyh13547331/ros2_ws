// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from cerberus_msgs:srv/SetMode.idl
// generated code does not contain a copyright notice
#include "cerberus_msgs/srv/detail/set_mode__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"

// Include directives for member types
// Member `mode`
// Member `enable_classes`
#include "rosidl_runtime_c/string_functions.h"

bool
cerberus_msgs__srv__SetMode_Request__init(cerberus_msgs__srv__SetMode_Request * msg)
{
  if (!msg) {
    return false;
  }
  // mode
  if (!rosidl_runtime_c__String__init(&msg->mode)) {
    cerberus_msgs__srv__SetMode_Request__fini(msg);
    return false;
  }
  // vision_enabled
  // enable_classes
  if (!rosidl_runtime_c__String__Sequence__init(&msg->enable_classes, 0)) {
    cerberus_msgs__srv__SetMode_Request__fini(msg);
    return false;
  }
  return true;
}

void
cerberus_msgs__srv__SetMode_Request__fini(cerberus_msgs__srv__SetMode_Request * msg)
{
  if (!msg) {
    return;
  }
  // mode
  rosidl_runtime_c__String__fini(&msg->mode);
  // vision_enabled
  // enable_classes
  rosidl_runtime_c__String__Sequence__fini(&msg->enable_classes);
}

bool
cerberus_msgs__srv__SetMode_Request__are_equal(const cerberus_msgs__srv__SetMode_Request * lhs, const cerberus_msgs__srv__SetMode_Request * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // mode
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->mode), &(rhs->mode)))
  {
    return false;
  }
  // vision_enabled
  if (lhs->vision_enabled != rhs->vision_enabled) {
    return false;
  }
  // enable_classes
  if (!rosidl_runtime_c__String__Sequence__are_equal(
      &(lhs->enable_classes), &(rhs->enable_classes)))
  {
    return false;
  }
  return true;
}

bool
cerberus_msgs__srv__SetMode_Request__copy(
  const cerberus_msgs__srv__SetMode_Request * input,
  cerberus_msgs__srv__SetMode_Request * output)
{
  if (!input || !output) {
    return false;
  }
  // mode
  if (!rosidl_runtime_c__String__copy(
      &(input->mode), &(output->mode)))
  {
    return false;
  }
  // vision_enabled
  output->vision_enabled = input->vision_enabled;
  // enable_classes
  if (!rosidl_runtime_c__String__Sequence__copy(
      &(input->enable_classes), &(output->enable_classes)))
  {
    return false;
  }
  return true;
}

cerberus_msgs__srv__SetMode_Request *
cerberus_msgs__srv__SetMode_Request__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cerberus_msgs__srv__SetMode_Request * msg = (cerberus_msgs__srv__SetMode_Request *)allocator.allocate(sizeof(cerberus_msgs__srv__SetMode_Request), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(cerberus_msgs__srv__SetMode_Request));
  bool success = cerberus_msgs__srv__SetMode_Request__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
cerberus_msgs__srv__SetMode_Request__destroy(cerberus_msgs__srv__SetMode_Request * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    cerberus_msgs__srv__SetMode_Request__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
cerberus_msgs__srv__SetMode_Request__Sequence__init(cerberus_msgs__srv__SetMode_Request__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cerberus_msgs__srv__SetMode_Request * data = NULL;

  if (size) {
    data = (cerberus_msgs__srv__SetMode_Request *)allocator.zero_allocate(size, sizeof(cerberus_msgs__srv__SetMode_Request), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = cerberus_msgs__srv__SetMode_Request__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        cerberus_msgs__srv__SetMode_Request__fini(&data[i - 1]);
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
cerberus_msgs__srv__SetMode_Request__Sequence__fini(cerberus_msgs__srv__SetMode_Request__Sequence * array)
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
      cerberus_msgs__srv__SetMode_Request__fini(&array->data[i]);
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

cerberus_msgs__srv__SetMode_Request__Sequence *
cerberus_msgs__srv__SetMode_Request__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cerberus_msgs__srv__SetMode_Request__Sequence * array = (cerberus_msgs__srv__SetMode_Request__Sequence *)allocator.allocate(sizeof(cerberus_msgs__srv__SetMode_Request__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = cerberus_msgs__srv__SetMode_Request__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
cerberus_msgs__srv__SetMode_Request__Sequence__destroy(cerberus_msgs__srv__SetMode_Request__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    cerberus_msgs__srv__SetMode_Request__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
cerberus_msgs__srv__SetMode_Request__Sequence__are_equal(const cerberus_msgs__srv__SetMode_Request__Sequence * lhs, const cerberus_msgs__srv__SetMode_Request__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!cerberus_msgs__srv__SetMode_Request__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
cerberus_msgs__srv__SetMode_Request__Sequence__copy(
  const cerberus_msgs__srv__SetMode_Request__Sequence * input,
  cerberus_msgs__srv__SetMode_Request__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(cerberus_msgs__srv__SetMode_Request);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    cerberus_msgs__srv__SetMode_Request * data =
      (cerberus_msgs__srv__SetMode_Request *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!cerberus_msgs__srv__SetMode_Request__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          cerberus_msgs__srv__SetMode_Request__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!cerberus_msgs__srv__SetMode_Request__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}


// Include directives for member types
// Member `message`
// already included above
// #include "rosidl_runtime_c/string_functions.h"

bool
cerberus_msgs__srv__SetMode_Response__init(cerberus_msgs__srv__SetMode_Response * msg)
{
  if (!msg) {
    return false;
  }
  // success
  // message
  if (!rosidl_runtime_c__String__init(&msg->message)) {
    cerberus_msgs__srv__SetMode_Response__fini(msg);
    return false;
  }
  return true;
}

void
cerberus_msgs__srv__SetMode_Response__fini(cerberus_msgs__srv__SetMode_Response * msg)
{
  if (!msg) {
    return;
  }
  // success
  // message
  rosidl_runtime_c__String__fini(&msg->message);
}

bool
cerberus_msgs__srv__SetMode_Response__are_equal(const cerberus_msgs__srv__SetMode_Response * lhs, const cerberus_msgs__srv__SetMode_Response * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // success
  if (lhs->success != rhs->success) {
    return false;
  }
  // message
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->message), &(rhs->message)))
  {
    return false;
  }
  return true;
}

bool
cerberus_msgs__srv__SetMode_Response__copy(
  const cerberus_msgs__srv__SetMode_Response * input,
  cerberus_msgs__srv__SetMode_Response * output)
{
  if (!input || !output) {
    return false;
  }
  // success
  output->success = input->success;
  // message
  if (!rosidl_runtime_c__String__copy(
      &(input->message), &(output->message)))
  {
    return false;
  }
  return true;
}

cerberus_msgs__srv__SetMode_Response *
cerberus_msgs__srv__SetMode_Response__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cerberus_msgs__srv__SetMode_Response * msg = (cerberus_msgs__srv__SetMode_Response *)allocator.allocate(sizeof(cerberus_msgs__srv__SetMode_Response), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(cerberus_msgs__srv__SetMode_Response));
  bool success = cerberus_msgs__srv__SetMode_Response__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
cerberus_msgs__srv__SetMode_Response__destroy(cerberus_msgs__srv__SetMode_Response * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    cerberus_msgs__srv__SetMode_Response__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
cerberus_msgs__srv__SetMode_Response__Sequence__init(cerberus_msgs__srv__SetMode_Response__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cerberus_msgs__srv__SetMode_Response * data = NULL;

  if (size) {
    data = (cerberus_msgs__srv__SetMode_Response *)allocator.zero_allocate(size, sizeof(cerberus_msgs__srv__SetMode_Response), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = cerberus_msgs__srv__SetMode_Response__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        cerberus_msgs__srv__SetMode_Response__fini(&data[i - 1]);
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
cerberus_msgs__srv__SetMode_Response__Sequence__fini(cerberus_msgs__srv__SetMode_Response__Sequence * array)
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
      cerberus_msgs__srv__SetMode_Response__fini(&array->data[i]);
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

cerberus_msgs__srv__SetMode_Response__Sequence *
cerberus_msgs__srv__SetMode_Response__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cerberus_msgs__srv__SetMode_Response__Sequence * array = (cerberus_msgs__srv__SetMode_Response__Sequence *)allocator.allocate(sizeof(cerberus_msgs__srv__SetMode_Response__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = cerberus_msgs__srv__SetMode_Response__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
cerberus_msgs__srv__SetMode_Response__Sequence__destroy(cerberus_msgs__srv__SetMode_Response__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    cerberus_msgs__srv__SetMode_Response__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
cerberus_msgs__srv__SetMode_Response__Sequence__are_equal(const cerberus_msgs__srv__SetMode_Response__Sequence * lhs, const cerberus_msgs__srv__SetMode_Response__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!cerberus_msgs__srv__SetMode_Response__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
cerberus_msgs__srv__SetMode_Response__Sequence__copy(
  const cerberus_msgs__srv__SetMode_Response__Sequence * input,
  cerberus_msgs__srv__SetMode_Response__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(cerberus_msgs__srv__SetMode_Response);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    cerberus_msgs__srv__SetMode_Response * data =
      (cerberus_msgs__srv__SetMode_Response *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!cerberus_msgs__srv__SetMode_Response__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          cerberus_msgs__srv__SetMode_Response__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!cerberus_msgs__srv__SetMode_Response__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
