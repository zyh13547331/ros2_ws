// VelocityIntent
// cmd_vel -> 左右轮速意图：差速解算、限幅、看门狗超时、轮速死区补偿。
#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "cerberus_chassis_cpp/protocol.hpp"
#include "cerberus_chassis_cpp/util.hpp"

namespace cerberus_chassis_cpp
{

class VelocityIntent
{
public:
  VelocityIntent(
    rclcpp::Node * node, double track_mm, int max_mmps, double timeout_s,
    double stall_grace_s, double deadband_mmps, double deadband_floor_mmps)
  : node_(node), track_mm_(track_mm), max_mmps_(max_mmps), timeout_s_(timeout_s),
    stall_grace_s_(stall_grace_s),
    deadband_mmps_(std::abs(deadband_mmps)),
    deadband_floor_mmps_(std::abs(deadband_floor_mmps)) {}

  std::pair<int, int> targets() const
  {
    std::lock_guard<std::mutex> lk(m_);
    return {left_, right_};
  }
  int left() const
  {
    std::lock_guard<std::mutex> lk(m_);
    return left_;
  }
  int right() const
  {
    std::lock_guard<std::mutex> lk(m_);
    return right_;
  }
  bool expired() const
  {
    std::lock_guard<std::mutex> lk(m_);
    return expired_;
  }
  double timeout_s() const {return timeout_s_;}
  std::optional<double> age() const
  {
    std::lock_guard<std::mutex> lk(m_);
    if (!last_cmd_time_) {
      return std::nullopt;
    }
    return mono() - *last_cmd_time_;
  }

  // Twist(m/s, rad/s) -> 左右轮目标轮速(mm/s)：差速解算 + 限幅，并喂狗
  void update_from_twist(const geometry_msgs::msg::Twist & msg)
  {
    const double v = msg.linear.x * 1000.0;
    const double w = msg.angular.z;
    int vl = static_cast<int>(v - w * track_mm_ / 2.0);
    int vr = static_cast<int>(v + w * track_mm_ / 2.0);
    vl = deadband(std::max(-max_mmps_, std::min(max_mmps_, vl)));
    vr = deadband(std::max(-max_mmps_, std::min(max_mmps_, vr)));
    std::lock_guard<std::mutex> lk(m_);
    left_ = vl;
    right_ = vr;
    last_cmd_time_ = mono();
    expired_ = false;
    not_allowed_since_.reset();
  }

  void clear()
  {
    std::lock_guard<std::mutex> lk(m_);
    left_ = right_ = 0;
  }

  // 底盘上报「不在受控运行」时延时撤销速度意图（详见 velocity_intent.py）。
  // 立即 clear() 会把刚下发的目标擦成 0：上行 100Hz 而底盘在反向保护/刚使能/
  // 降速瞬间可能有一两帧不带 MOTION_EN，表现为“起步迟钝、偶发不动”。
  bool observe_motion_allowed(bool allowed)
  {
    const double now = mono();
    std::lock_guard<std::mutex> lk(m_);
    if (allowed) {
      not_allowed_since_.reset();
      return false;
    }
    if (!not_allowed_since_) {
      not_allowed_since_ = now;
      return false;
    }
    if (now - *not_allowed_since_ < stall_grace_s_) {
      return false;
    }
    if (left_ == 0 && right_ == 0) {
      return false;
    }
    left_ = right_ = 0;
    return true;
  }

  // 在下行定时器里周期调用；只在“刚判定超时”那一刻返回 true
  bool check_timeout()
  {
    if (timeout_s_ <= 0.0) {
      return false;
    }
    std::lock_guard<std::mutex> lk(m_);
    if (!last_cmd_time_) {
      return false;
    }
    if (mono() - *last_cmd_time_ <= timeout_s_) {
      expired_ = false;
      return false;
    }
    if (expired_) {
      return false;
    }
    expired_ = true;
    left_ = right_ = 0;
    return true;
  }

private:
  // 轮速死区补偿：0 保持 0；(floor, deadband) 抬到 deadband，符号不变。
  // floor 以下视为噪声直接归零，否则终点附近 1~5mm/s 的抖动会变成原地咕涌。
  int deadband(int value)
  {
    if (deadband_mmps_ <= 0.0 || value == 0) {
      return value;
    }
    const double mag = std::abs(value);
    if (mag < deadband_floor_mmps_) {
      return 0;
    }
    if (mag < deadband_mmps_) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 5000,
        "轮速 %dmm/s 落在死区，已抬到 ±%.0f（死区补偿）", value, deadband_mmps_);
      return static_cast<int>(deadband_mmps_) * (value > 0 ? 1 : -1);
    }
    return value;
  }

  rclcpp::Node * node_;
  double track_mm_;
  int max_mmps_;
  double timeout_s_;
  double stall_grace_s_;
  double deadband_mmps_;
  double deadband_floor_mmps_;
  mutable std::mutex m_;
  int left_ = 0;
  int right_ = 0;
  std::optional<double> last_cmd_time_;
  bool expired_ = false;
  std::optional<double> not_allowed_since_;
};

}  // namespace cerberus_chassis_cpp
