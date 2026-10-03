// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from cerberus_msgs:srv/VerifyCode.idl
// generated code does not contain a copyright notice
#include "cerberus_msgs/srv/detail/verify_code__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"

// Include directives for member types
// Member `code`
// Member `order_id`
#include "rosidl_runtime_c/string_functions.h"

bool
cerberus_msgs__srv__VerifyCode_Request__init(cerberus_msgs__srv__VerifyCode_Request * msg)
{
  if (!msg) {
    return false;
  }
  // code
  if (!rosidl_runtime_c__String__init(&msg->code)) {
    cerberus_msgs__srv__VerifyCode_Request__fini(msg);
    return false;
  }
  // order_id
  if (!rosidl_runtime_c__String__init(&msg->order_id)) {
    cerberus_msgs__srv__VerifyCode_Request__fini(msg);
    return false;
  }
  return true;
}

void
cerberus_msgs__srv__VerifyCode_Request__fini(cerberus_msgs__srv__VerifyCode_Request * msg)
{
  if (!msg) {
    return;
  }
  // code
  rosidl_runtime_c__String__fini(&msg->code);
  // order_id
  rosidl_runtime_c__String__fini(&msg->order_id);
}

bool
cerberus_msgs__srv__VerifyCode_Request__are_equal(const cerberus_msgs__srv__VerifyCode_Request * lhs, const cerberus_msgs__srv__VerifyCode_Request * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // code
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->code), &(rhs->code)))
  {
    return false;
  }
  // order_id
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->order_id), &(rhs->order_id)))
  {
    return false;
  }
  return true;
}

bool
cerberus_msgs__srv__VerifyCode_Request__copy(
  const cerberus_msgs__srv__VerifyCode_Request * input,
  cerberus_msgs__srv__VerifyCode_Request * output)
{
  if (!input || !output) {
    return false;
  }
  // code
  if (!rosidl_runtime_c__String__copy(
      &(input->code), &(output->code)))
  {
    return false;
  }
  // order_id
  if (!rosidl_runtime_c__String__copy(
      &(input->order_id), &(output->order_id)))
  {
    return false;
  }
  return true;
}

cerberus_msgs__srv__VerifyCode_Request *
cerberus_msgs__srv__VerifyCode_Request__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cerberus_msgs__srv__VerifyCode_Request * msg = (cerberus_msgs__srv__VerifyCode_Request *)allocator.allocate(sizeof(cerberus_msgs__srv__VerifyCode_Request), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(cerberus_msgs__srv__VerifyCode_Request));
  bool success = cerberus_msgs__srv__VerifyCode_Request__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
cerberus_msgs__srv__VerifyCode_Request__destroy(cerberus_msgs__srv__VerifyCode_Request * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    cerberus_msgs__srv__VerifyCode_Request__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
cerberus_msgs__srv__VerifyCode_Request__Sequence__init(cerberus_msgs__srv__VerifyCode_Request__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cerberus_msgs__srv__VerifyCode_Request * data = NULL;

  if (size) {
    data = (cerberus_msgs__srv__VerifyCode_Request *)allocator.zero_allocate(size, sizeof(cerberus_msgs__srv__VerifyCode_Request), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = cerberus_msgs__srv__VerifyCode_Request__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        cerberus_msgs__srv__VerifyCode_Request__fini(&data[i - 1]);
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
cerberus_msgs__srv__VerifyCode_Request__Sequence__fini(cerberus_msgs__srv__VerifyCode_Request__Sequence * array)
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
      cerberus_msgs__srv__VerifyCode_Request__fini(&array->data[i]);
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

cerberus_msgs__srv__VerifyCode_Request__Sequence *
cerberus_msgs__srv__VerifyCode_Request__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cerberus_msgs__srv__VerifyCode_Request__Sequence * array = (cerberus_msgs__srv__VerifyCode_Request__Sequence *)allocator.allocate(sizeof(cerberus_msgs__srv__VerifyCode_Request__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = cerberus_msgs__srv__VerifyCode_Request__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
cerberus_msgs__srv__VerifyCode_Request__Sequence__destroy(cerberus_msgs__srv__VerifyCode_Request__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    cerberus_msgs__srv__VerifyCode_Request__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
cerberus_msgs__srv__VerifyCode_Request__Sequence__are_equal(const cerberus_msgs__srv__VerifyCode_Request__Sequence * lhs, const cerberus_msgs__srv__VerifyCode_Request__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!cerberus_msgs__srv__VerifyCode_Request__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
cerberus_msgs__srv__VerifyCode_Request__Sequence__copy(
  const cerberus_msgs__srv__VerifyCode_Request__Sequence * input,
  cerberus_msgs__srv__VerifyCode_Request__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(cerberus_msgs__srv__VerifyCode_Request);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    cerberus_msgs__srv__VerifyCode_Request * data =
      (cerberus_msgs__srv__VerifyCode_Request *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!cerberus_msgs__srv__VerifyCode_Request__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          cerberus_msgs__srv__VerifyCode_Request__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!cerberus_msgs__srv__VerifyCode_Request__copy(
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
cerberus_msgs__srv__VerifyCode_Response__init(cerberus_msgs__srv__VerifyCode_Response * msg)
{
  if (!msg) {
    return false;
  }
  // success
  // message
  if (!rosidl_runtime_c__String__init(&msg->message)) {
    cerberus_msgs__srv__VerifyCode_Response__fini(msg);
    return false;
  }
  return true;
}

void
cerberus_msgs__srv__VerifyCode_Response__fini(cerberus_msgs__srv__VerifyCode_Response * msg)
{
  if (!msg) {
    return;
  }
  // success
  // message
  rosidl_runtime_c__String__fini(&msg->message);
}

bool
cerberus_msgs__srv__VerifyCode_Response__are_equal(const cerberus_msgs__srv__VerifyCode_Response * lhs, const cerberus_msgs__srv__VerifyCode_Response * rhs)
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
cerberus_msgs__srv__VerifyCode_Response__copy(
  const cerberus_msgs__srv__VerifyCode_Response * input,
  cerberus_msgs__srv__VerifyCode_Response * output)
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

cerberus_msgs__srv__VerifyCode_Response *
cerberus_msgs__srv__VerifyCode_Response__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cerberus_msgs__srv__VerifyCode_Response * msg = (cerberus_msgs__srv__VerifyCode_Response *)allocator.allocate(sizeof(cerberus_msgs__srv__VerifyCode_Response), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(cerberus_msgs__srv__VerifyCode_Response));
  bool success = cerberus_msgs__srv__VerifyCode_Response__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
cerberus_msgs__srv__VerifyCode_Response__destroy(cerberus_msgs__srv__VerifyCode_Response * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    cerberus_msgs__srv__VerifyCode_Response__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
cerberus_msgs__srv__VerifyCode_Response__Sequence__init(cerberus_msgs__srv__VerifyCode_Response__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cerberus_msgs__srv__VerifyCode_Response * data = NULL;

  if (size) {
    data = (cerberus_msgs__srv__VerifyCode_Response *)allocator.zero_allocate(size, sizeof(cerberus_msgs__srv__VerifyCode_Response), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = cerberus_msgs__srv__VerifyCode_Response__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        cerberus_msgs__srv__VerifyCode_Response__fini(&data[i - 1]);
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
cerberus_msgs__srv__VerifyCode_Response__Sequence__fini(cerberus_msgs__srv__VerifyCode_Response__Sequence * array)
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
      cerberus_msgs__srv__VerifyCode_Response__fini(&array->data[i]);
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

cerberus_msgs__srv__VerifyCode_Response__Sequence *
cerberus_msgs__srv__VerifyCode_Response__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cerberus_msgs__srv__VerifyCode_Response__Sequence * array = (cerberus_msgs__srv__VerifyCode_Response__Sequence *)allocator.allocate(sizeof(cerberus_msgs__srv__VerifyCode_Response__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = cerberus_msgs__srv__VerifyCode_Response__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
cerberus_msgs__srv__VerifyCode_Response__Sequence__destroy(cerberus_msgs__srv__VerifyCode_Response__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    cerberus_msgs__srv__VerifyCode_Response__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
cerberus_msgs__srv__VerifyCode_Response__Sequence__are_equal(const cerberus_msgs__srv__VerifyCode_Response__Sequence * lhs, const cerberus_msgs__srv__VerifyCode_Response__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!cerberus_msgs__srv__VerifyCode_Response__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
cerberus_msgs__srv__VerifyCode_Response__Sequence__copy(
  const cerberus_msgs__srv__VerifyCode_Response__Sequence * input,
  cerberus_msgs__srv__VerifyCode_Response__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(cerberus_msgs__srv__VerifyCode_Response);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    cerberus_msgs__srv__VerifyCode_Response * data =
      (cerberus_msgs__srv__VerifyCode_Response *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!cerberus_msgs__srv__VerifyCode_Response__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          cerberus_msgs__srv__VerifyCode_Response__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!cerberus_msgs__srv__VerifyCode_Response__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
