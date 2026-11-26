// 视觉联动。1:1 移植自 mode_manager.py 的 _apply_vision / _on_vision_done。
#include "cerberus_task_cpp/vision_link.hpp"

#include <algorithm>

namespace cerberus_task_cpp
{
VisionLink::VisionLink(rclcpp::Node * node, const ModeParams & params)
: node_(node), params_(params), logger_(node->get_logger())
{
  // 延迟创建：视觉没起时也不能报错，service_is_ready() 自己会返回 false。
  client_ = node_->create_client<cerberus_msgs::srv::SetVision>(
    "/cerberus/vision/set_vision");
}

std::vector<std::string> VisionLink::classes_for(const std::string & mode) const
{
  const std::vector<std::string> * src = nullptr;
  if (mode == kFollow) {
    src = &params_.classes_follow;
  } else if (mode == kWaypoint) {
    src = &params_.classes_waypoint;
  } else if (mode == kTeleop) {
    src = &params_.classes_teleop;
  }
  if (src == nullptr) {
    return {};
  }
  // 过滤掉哨兵和空串
  std::vector<std::string> out;
  for (const auto & c : *src) {
    if (!c.empty() && c != kKeepClasses) {
      out.push_back(c);
    }
  }
  return out;
}

std::string VisionLink::apply(
  const std::string & mode, const std::vector<std::string> & requested_classes)
{
  if (!params_.auto_vision) {
    return {};
  }
  if (!client_->service_is_ready()) {
    return "视觉节点不在线，未联动";
  }

  const bool idle_like = (mode == kIdle || mode == kEstop);
  const bool want_enabled = idle_like ? !params_.vision_off_when_idle : true;

  // 请求里给了就听请求的，没给就按模式默认
  std::vector<std::string> classes;
  for (const auto & c : requested_classes) {
    if (!c.empty()) {
      classes.push_back(c);
    }
  }
  if (classes.empty() && !idle_like) {
    classes = classes_for(mode);
  }

  auto req = std::make_shared<cerberus_msgs::srv::SetVision::Request>();
  req->enabled = want_enabled;
  // 哨兵：不修改
  req->confidence_threshold = 0.0f;
  req->infer_interval = 0;
  req->set_classes = !classes.empty();
  req->enable_classes = classes;

  // 异步调用：仲裁器是 20Hz 的控制环，绝不能在这里阻塞等视觉。
  // 回调只用于打日志，失败也不影响模式切换。
  client_->async_send_request(
    req,
    [this, mode](rclcpp::Client<cerberus_msgs::srv::SetVision>::SharedFuture fut) {
      const auto resp = fut.get();
      if (!resp) {
        RCLCPP_WARN(logger_, "切模式后设置视觉：无响应");
        return;
      }
      if (!resp->success) {
        RCLCPP_WARN(
          logger_, "切模式后设置视觉被拒：%s", resp->message.c_str());
        return;
      }
      RCLCPP_INFO(
        logger_, "视觉已跟随模式 %s：%s", mode.c_str(), resp->message.c_str());
    });

  if (!want_enabled) {
    return "视觉已关闭";
  }
  if (!classes.empty()) {
    std::string joined;
    for (size_t k = 0; k < classes.size(); ++k) {
      if (k > 0) {
        joined += ", ";
      }
      joined += "'" + classes[k] + "'";
    }
    return "视觉白名单 -> [" + joined + "]";
  }
  return {};
}

}  // namespace cerberus_task_cpp