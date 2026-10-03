#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "cerberus_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__msg__Detection() -> *const std::ffi::c_void;
}

#[link(name = "cerberus_msgs__rosidl_generator_c")]
extern "C" {
    fn cerberus_msgs__msg__Detection__init(msg: *mut Detection) -> bool;
    fn cerberus_msgs__msg__Detection__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Detection>, size: usize) -> bool;
    fn cerberus_msgs__msg__Detection__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Detection>);
    fn cerberus_msgs__msg__Detection__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Detection>, out_seq: *mut rosidl_runtime_rs::Sequence<Detection>) -> bool;
}

// Corresponds to cerberus_msgs__msg__Detection
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// 目标类别编号

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Detection {

    // This member is not documented.
    #[allow(missing_docs)]
    pub class_id: u32,

    /// 目标类别名称
    pub class_name: rosidl_runtime_rs::String,

    /// 目标置信度，范围为 0.0 到 1.0
    pub confidence: f32,

    /// 检测框左上角坐标，单位为像素
    pub x_min: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub y_min: f32,

    /// 检测框右下角坐标，单位为像素
    pub x_max: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub y_max: f32,

}



impl Default for Detection {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !cerberus_msgs__msg__Detection__init(&mut msg as *mut _) {
        panic!("Call to cerberus_msgs__msg__Detection__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Detection {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__msg__Detection__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__msg__Detection__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__msg__Detection__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Detection {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Detection where Self: Sized {
  const TYPE_NAME: &'static str = "cerberus_msgs/msg/Detection";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__msg__Detection() }
  }
}


#[link(name = "cerberus_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__msg__DetectionArray() -> *const std::ffi::c_void;
}

#[link(name = "cerberus_msgs__rosidl_generator_c")]
extern "C" {
    fn cerberus_msgs__msg__DetectionArray__init(msg: *mut DetectionArray) -> bool;
    fn cerberus_msgs__msg__DetectionArray__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<DetectionArray>, size: usize) -> bool;
    fn cerberus_msgs__msg__DetectionArray__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<DetectionArray>);
    fn cerberus_msgs__msg__DetectionArray__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<DetectionArray>, out_seq: *mut rosidl_runtime_rs::Sequence<DetectionArray>) -> bool;
}

// Corresponds to cerberus_msgs__msg__DetectionArray
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// 图像的时间戳和相机坐标系

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct DetectionArray {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,

    /// 该图像中的目标检测结果
    pub detections: rosidl_runtime_rs::Sequence<super::super::msg::rmw::Detection>,

}



impl Default for DetectionArray {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !cerberus_msgs__msg__DetectionArray__init(&mut msg as *mut _) {
        panic!("Call to cerberus_msgs__msg__DetectionArray__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for DetectionArray {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__msg__DetectionArray__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__msg__DetectionArray__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__msg__DetectionArray__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for DetectionArray {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for DetectionArray where Self: Sized {
  const TYPE_NAME: &'static str = "cerberus_msgs/msg/DetectionArray";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__msg__DetectionArray() }
  }
}


#[link(name = "cerberus_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__msg__TaskCommand() -> *const std::ffi::c_void;
}

#[link(name = "cerberus_msgs__rosidl_generator_c")]
extern "C" {
    fn cerberus_msgs__msg__TaskCommand__init(msg: *mut TaskCommand) -> bool;
    fn cerberus_msgs__msg__TaskCommand__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<TaskCommand>, size: usize) -> bool;
    fn cerberus_msgs__msg__TaskCommand__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<TaskCommand>);
    fn cerberus_msgs__msg__TaskCommand__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<TaskCommand>, out_seq: *mut rosidl_runtime_rs::Sequence<TaskCommand>) -> bool;
}

// Corresponds to cerberus_msgs__msg__TaskCommand
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// 命令的时间戳和参考坐标系

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct TaskCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,

    /// 任务编号，用于关联任务状态
    pub task_id: rosidl_runtime_rs::String,

    /// 命令类型
    pub command_type: rosidl_runtime_rs::String,

    /// 目标地点
    pub target_location: rosidl_runtime_rs::String,

    /// 关联的订单编号
    pub order_id: rosidl_runtime_rs::String,

    /// 命令的附加参数
    pub payload: rosidl_runtime_rs::String,

}



impl Default for TaskCommand {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !cerberus_msgs__msg__TaskCommand__init(&mut msg as *mut _) {
        panic!("Call to cerberus_msgs__msg__TaskCommand__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for TaskCommand {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__msg__TaskCommand__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__msg__TaskCommand__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__msg__TaskCommand__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for TaskCommand {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for TaskCommand where Self: Sized {
  const TYPE_NAME: &'static str = "cerberus_msgs/msg/TaskCommand";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__msg__TaskCommand() }
  }
}


#[link(name = "cerberus_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__msg__TaskStatus() -> *const std::ffi::c_void;
}

#[link(name = "cerberus_msgs__rosidl_generator_c")]
extern "C" {
    fn cerberus_msgs__msg__TaskStatus__init(msg: *mut TaskStatus) -> bool;
    fn cerberus_msgs__msg__TaskStatus__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<TaskStatus>, size: usize) -> bool;
    fn cerberus_msgs__msg__TaskStatus__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<TaskStatus>);
    fn cerberus_msgs__msg__TaskStatus__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<TaskStatus>, out_seq: *mut rosidl_runtime_rs::Sequence<TaskStatus>) -> bool;
}

// Corresponds to cerberus_msgs__msg__TaskStatus
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// 状态更新时间和位姿参考坐标系

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct TaskStatus {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,

    /// 对应的任务编号
    pub task_id: rosidl_runtime_rs::String,

    /// 任务当前状态
    pub state: rosidl_runtime_rs::String,

    /// 任务进度，范围为 0.0 到 1.0
    pub progress: f32,

    /// 状态说明或失败原因
    pub message: rosidl_runtime_rs::String,

    /// 机器人当前位姿，坐标系由 header.frame_id 指定
    pub current_pose: geometry_msgs::msg::rmw::Pose,

}



impl Default for TaskStatus {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !cerberus_msgs__msg__TaskStatus__init(&mut msg as *mut _) {
        panic!("Call to cerberus_msgs__msg__TaskStatus__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for TaskStatus {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__msg__TaskStatus__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__msg__TaskStatus__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__msg__TaskStatus__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for TaskStatus {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for TaskStatus where Self: Sized {
  const TYPE_NAME: &'static str = "cerberus_msgs/msg/TaskStatus";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__msg__TaskStatus() }
  }
}


