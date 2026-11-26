// 视觉联动：切模式时顺手改视觉节点的白名单/开关。
//
// 单独拆出来的理由：这是整个仲裁器里唯一会「同步等外部服务」的地方，
// 而且它出任何错都绝不能把模式服务搞挂 —— 现场表现会是「切 teleop 后
// 车彻底不动」，很容易误判成底盘问题。单独一个类，边界看得清。
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <cerberus_msgs/srv/set_vision.hpp>

#include "cerberus_task_cpp/mode_params.hpp"

namespace cerberus_task_cpp
{
class VisionLink
{
public:
  VisionLink(rclcpp::Node * node, const ModeParams & params);

  // 按模式调整视觉，返回要拼进服务响应的一句说明（不需要改时返回空串）。
  //
  // 为什么不看 SetMode 请求里的 vision_enabled：
  // ROS 2 服务里没赋值的 bool 就是 false，调用方只想切模式时这个字段必然
  // 是 false，照它执行会把视觉误关掉。所以开关完全由 mode 决定，
  // 而请求里的 enable_classes 非空时以调用方为准（课上手填类别很方便）。
  //
  // requested_classes 来自 SetMode 请求；为空表示「按模式默认」。
  std::string apply(
    const std::string & mode, const std::vector<std::string> & requested_classes);

private:
  std::vector<std::string> classes_for(const std::string & mode) const;

  rclcpp::Node * node_ = nullptr;
  const ModeParams & params_;
  rclcpp::Client<cerberus_msgs::srv::SetVision>::SharedPtr client_;
  rclcpp::Logger logger_;
};

}  // namespace cerberus_task_cpp