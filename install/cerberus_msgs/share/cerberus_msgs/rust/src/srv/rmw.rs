#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



#[link(name = "cerberus_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__srv__SetMode_Request() -> *const std::ffi::c_void;
}

#[link(name = "cerberus_msgs__rosidl_generator_c")]
extern "C" {
    fn cerberus_msgs__srv__SetMode_Request__init(msg: *mut SetMode_Request) -> bool;
    fn cerberus_msgs__srv__SetMode_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetMode_Request>, size: usize) -> bool;
    fn cerberus_msgs__srv__SetMode_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetMode_Request>);
    fn cerberus_msgs__srv__SetMode_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetMode_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SetMode_Request>) -> bool;
}

// Corresponds to cerberus_msgs__srv__SetMode_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetMode_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub mode: rosidl_runtime_rs::String,

    /// 是否启用视觉处理
    pub vision_enabled: bool,

    /// 视觉处理需要启用的目标类别名称
    pub enable_classes: rosidl_runtime_rs::Sequence<rosidl_runtime_rs::String>,

}



impl Default for SetMode_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !cerberus_msgs__srv__SetMode_Request__init(&mut msg as *mut _) {
        panic!("Call to cerberus_msgs__srv__SetMode_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetMode_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__SetMode_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__SetMode_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__SetMode_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetMode_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetMode_Request where Self: Sized {
  const TYPE_NAME: &'static str = "cerberus_msgs/srv/SetMode_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__srv__SetMode_Request() }
  }
}


#[link(name = "cerberus_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__srv__SetMode_Response() -> *const std::ffi::c_void;
}

#[link(name = "cerberus_msgs__rosidl_generator_c")]
extern "C" {
    fn cerberus_msgs__srv__SetMode_Response__init(msg: *mut SetMode_Response) -> bool;
    fn cerberus_msgs__srv__SetMode_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetMode_Response>, size: usize) -> bool;
    fn cerberus_msgs__srv__SetMode_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetMode_Response>);
    fn cerberus_msgs__srv__SetMode_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetMode_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SetMode_Response>) -> bool;
}

// Corresponds to cerberus_msgs__srv__SetMode_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetMode_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub success: bool,

    /// 处理结果说明
    pub message: rosidl_runtime_rs::String,

}



impl Default for SetMode_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !cerberus_msgs__srv__SetMode_Response__init(&mut msg as *mut _) {
        panic!("Call to cerberus_msgs__srv__SetMode_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetMode_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__SetMode_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__SetMode_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__SetMode_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetMode_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetMode_Response where Self: Sized {
  const TYPE_NAME: &'static str = "cerberus_msgs/srv/SetMode_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__srv__SetMode_Response() }
  }
}


#[link(name = "cerberus_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__srv__SetVision_Request() -> *const std::ffi::c_void;
}

#[link(name = "cerberus_msgs__rosidl_generator_c")]
extern "C" {
    fn cerberus_msgs__srv__SetVision_Request__init(msg: *mut SetVision_Request) -> bool;
    fn cerberus_msgs__srv__SetVision_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetVision_Request>, size: usize) -> bool;
    fn cerberus_msgs__srv__SetVision_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetVision_Request>);
    fn cerberus_msgs__srv__SetVision_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetVision_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SetVision_Request>) -> bool;
}

// Corresponds to cerberus_msgs__srv__SetVision_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetVision_Request {
    /// 视觉总开关。false 时停止预处理 + NPU 推理，只保留解码前的取流。
    pub enabled: bool,

    /// 置信度阈值 [0,1]；<=0 表示不修改。
    pub confidence_threshold: f32,

    /// 每 N 帧推理一次；<=0 表示不修改。
    pub infer_interval: i32,

    /// 是否用下面的 enable_classes 覆盖类别白名单；false 时忽略该字段。
    pub set_classes: bool,

    /// 类别白名单；空数组表示“全部类别”。
    pub enable_classes: rosidl_runtime_rs::Sequence<rosidl_runtime_rs::String>,

}



impl Default for SetVision_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !cerberus_msgs__srv__SetVision_Request__init(&mut msg as *mut _) {
        panic!("Call to cerberus_msgs__srv__SetVision_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetVision_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__SetVision_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__SetVision_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__SetVision_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetVision_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetVision_Request where Self: Sized {
  const TYPE_NAME: &'static str = "cerberus_msgs/srv/SetVision_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__srv__SetVision_Request() }
  }
}


#[link(name = "cerberus_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__srv__SetVision_Response() -> *const std::ffi::c_void;
}

#[link(name = "cerberus_msgs__rosidl_generator_c")]
extern "C" {
    fn cerberus_msgs__srv__SetVision_Response__init(msg: *mut SetVision_Response) -> bool;
    fn cerberus_msgs__srv__SetVision_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetVision_Response>, size: usize) -> bool;
    fn cerberus_msgs__srv__SetVision_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetVision_Response>);
    fn cerberus_msgs__srv__SetVision_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetVision_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SetVision_Response>) -> bool;
}

// Corresponds to cerberus_msgs__srv__SetVision_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetVision_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub success: bool,

    /// 结果说明，成功时返回当前生效值。
    pub message: rosidl_runtime_rs::String,

}



impl Default for SetVision_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !cerberus_msgs__srv__SetVision_Response__init(&mut msg as *mut _) {
        panic!("Call to cerberus_msgs__srv__SetVision_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetVision_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__SetVision_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__SetVision_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__SetVision_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetVision_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetVision_Response where Self: Sized {
  const TYPE_NAME: &'static str = "cerberus_msgs/srv/SetVision_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__srv__SetVision_Response() }
  }
}


#[link(name = "cerberus_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__srv__VerifyCode_Request() -> *const std::ffi::c_void;
}

#[link(name = "cerberus_msgs__rosidl_generator_c")]
extern "C" {
    fn cerberus_msgs__srv__VerifyCode_Request__init(msg: *mut VerifyCode_Request) -> bool;
    fn cerberus_msgs__srv__VerifyCode_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<VerifyCode_Request>, size: usize) -> bool;
    fn cerberus_msgs__srv__VerifyCode_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<VerifyCode_Request>);
    fn cerberus_msgs__srv__VerifyCode_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<VerifyCode_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<VerifyCode_Request>) -> bool;
}

// Corresponds to cerberus_msgs__srv__VerifyCode_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct VerifyCode_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub code: rosidl_runtime_rs::String,

    /// 对应的订单编号
    pub order_id: rosidl_runtime_rs::String,

}



impl Default for VerifyCode_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !cerberus_msgs__srv__VerifyCode_Request__init(&mut msg as *mut _) {
        panic!("Call to cerberus_msgs__srv__VerifyCode_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for VerifyCode_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__VerifyCode_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__VerifyCode_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__VerifyCode_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for VerifyCode_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for VerifyCode_Request where Self: Sized {
  const TYPE_NAME: &'static str = "cerberus_msgs/srv/VerifyCode_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__srv__VerifyCode_Request() }
  }
}


#[link(name = "cerberus_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__srv__VerifyCode_Response() -> *const std::ffi::c_void;
}

#[link(name = "cerberus_msgs__rosidl_generator_c")]
extern "C" {
    fn cerberus_msgs__srv__VerifyCode_Response__init(msg: *mut VerifyCode_Response) -> bool;
    fn cerberus_msgs__srv__VerifyCode_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<VerifyCode_Response>, size: usize) -> bool;
    fn cerberus_msgs__srv__VerifyCode_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<VerifyCode_Response>);
    fn cerberus_msgs__srv__VerifyCode_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<VerifyCode_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<VerifyCode_Response>) -> bool;
}

// Corresponds to cerberus_msgs__srv__VerifyCode_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct VerifyCode_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub success: bool,

    /// 验证结果说明
    pub message: rosidl_runtime_rs::String,

}



impl Default for VerifyCode_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !cerberus_msgs__srv__VerifyCode_Response__init(&mut msg as *mut _) {
        panic!("Call to cerberus_msgs__srv__VerifyCode_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for VerifyCode_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__VerifyCode_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__VerifyCode_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cerberus_msgs__srv__VerifyCode_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for VerifyCode_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for VerifyCode_Response where Self: Sized {
  const TYPE_NAME: &'static str = "cerberus_msgs/srv/VerifyCode_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__cerberus_msgs__srv__VerifyCode_Response() }
  }
}






#[link(name = "cerberus_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__cerberus_msgs__srv__SetMode() -> *const std::ffi::c_void;
}

// Corresponds to cerberus_msgs__srv__SetMode
#[allow(missing_docs, non_camel_case_types)]
pub struct SetMode;

impl rosidl_runtime_rs::Service for SetMode {
    type Request = SetMode_Request;
    type Response = SetMode_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__cerberus_msgs__srv__SetMode() }
    }
}




#[link(name = "cerberus_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__cerberus_msgs__srv__SetVision() -> *const std::ffi::c_void;
}

// Corresponds to cerberus_msgs__srv__SetVision
#[allow(missing_docs, non_camel_case_types)]
pub struct SetVision;

impl rosidl_runtime_rs::Service for SetVision {
    type Request = SetVision_Request;
    type Response = SetVision_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__cerberus_msgs__srv__SetVision() }
    }
}




#[link(name = "cerberus_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__cerberus_msgs__srv__VerifyCode() -> *const std::ffi::c_void;
}

// Corresponds to cerberus_msgs__srv__VerifyCode
#[allow(missing_docs, non_camel_case_types)]
pub struct VerifyCode;

impl rosidl_runtime_rs::Service for VerifyCode {
    type Request = VerifyCode_Request;
    type Response = VerifyCode_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__cerberus_msgs__srv__VerifyCode() }
    }
}


