#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};




// Corresponds to cerberus_msgs__srv__SetMode_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetMode_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub mode: std::string::String,

    /// 是否启用视觉处理
    pub vision_enabled: bool,

    /// 视觉处理需要启用的目标类别名称
    pub enable_classes: Vec<std::string::String>,

}



impl Default for SetMode_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetMode_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SetMode_Request {
  type RmwMsg = super::srv::rmw::SetMode_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        mode: msg.mode.as_str().into(),
        vision_enabled: msg.vision_enabled,
        enable_classes: msg.enable_classes
          .into_iter()
          .map(|elem| elem.as_str().into())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        mode: msg.mode.as_str().into(),
      vision_enabled: msg.vision_enabled,
        enable_classes: msg.enable_classes
          .iter()
          .map(|elem| elem.as_str().into())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      mode: msg.mode.to_string(),
      vision_enabled: msg.vision_enabled,
      enable_classes: msg.enable_classes
          .into_iter()
          .map(|elem| elem.to_string())
          .collect(),
    }
  }
}


// Corresponds to cerberus_msgs__srv__SetMode_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetMode_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub success: bool,

    /// 处理结果说明
    pub message: std::string::String,

}



impl Default for SetMode_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetMode_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SetMode_Response {
  type RmwMsg = super::srv::rmw::SetMode_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        success: msg.success,
        message: msg.message.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      success: msg.success,
        message: msg.message.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      success: msg.success,
      message: msg.message.to_string(),
    }
  }
}


// Corresponds to cerberus_msgs__srv__SetVision_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    pub enable_classes: Vec<std::string::String>,

}



impl Default for SetVision_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetVision_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SetVision_Request {
  type RmwMsg = super::srv::rmw::SetVision_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        enabled: msg.enabled,
        confidence_threshold: msg.confidence_threshold,
        infer_interval: msg.infer_interval,
        set_classes: msg.set_classes,
        enable_classes: msg.enable_classes
          .into_iter()
          .map(|elem| elem.as_str().into())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      enabled: msg.enabled,
      confidence_threshold: msg.confidence_threshold,
      infer_interval: msg.infer_interval,
      set_classes: msg.set_classes,
        enable_classes: msg.enable_classes
          .iter()
          .map(|elem| elem.as_str().into())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      enabled: msg.enabled,
      confidence_threshold: msg.confidence_threshold,
      infer_interval: msg.infer_interval,
      set_classes: msg.set_classes,
      enable_classes: msg.enable_classes
          .into_iter()
          .map(|elem| elem.to_string())
          .collect(),
    }
  }
}


// Corresponds to cerberus_msgs__srv__SetVision_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetVision_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub success: bool,

    /// 结果说明，成功时返回当前生效值。
    pub message: std::string::String,

}



impl Default for SetVision_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetVision_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SetVision_Response {
  type RmwMsg = super::srv::rmw::SetVision_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        success: msg.success,
        message: msg.message.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      success: msg.success,
        message: msg.message.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      success: msg.success,
      message: msg.message.to_string(),
    }
  }
}


// Corresponds to cerberus_msgs__srv__VerifyCode_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct VerifyCode_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub code: std::string::String,

    /// 对应的订单编号
    pub order_id: std::string::String,

}



impl Default for VerifyCode_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::VerifyCode_Request::default())
  }
}

impl rosidl_runtime_rs::Message for VerifyCode_Request {
  type RmwMsg = super::srv::rmw::VerifyCode_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        code: msg.code.as_str().into(),
        order_id: msg.order_id.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        code: msg.code.as_str().into(),
        order_id: msg.order_id.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      code: msg.code.to_string(),
      order_id: msg.order_id.to_string(),
    }
  }
}


// Corresponds to cerberus_msgs__srv__VerifyCode_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct VerifyCode_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub success: bool,

    /// 验证结果说明
    pub message: std::string::String,

}



impl Default for VerifyCode_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::VerifyCode_Response::default())
  }
}

impl rosidl_runtime_rs::Message for VerifyCode_Response {
  type RmwMsg = super::srv::rmw::VerifyCode_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        success: msg.success,
        message: msg.message.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      success: msg.success,
        message: msg.message.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      success: msg.success,
      message: msg.message.to_string(),
    }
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


