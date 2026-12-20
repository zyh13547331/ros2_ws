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
    double stall_grace_s, double deadband_mmps, double deadband_floor_mmps,
    bool dither_enabled = false)
  : node_(node), track_mm_(track_mm), max_mmps_(max_mmps), timeout_s_(timeout_s),
    stall_grace_s_(stall_grace_s),
    deadband_mmps_(std::abs(deadband_mmps)),
    deadband_floor_mmps_(std::abs(deadband_floor_mmps)),
    dither_enabled_(dither_enabled) {}

  std::pair<int, int> targets() const
  {
    std::lock_guard<std::mutex> lk(m_);
    if (!dither_enabled_) {
      return {left_, right_};
    }
    // 抖振必须在【下发节奏】（50Hz）上做，不能在 update_from_twist
    // （cmd_vel 约 6Hz）上做 —— 否则一个脉冲持续 0.17s，车身会一顿一顿。
    // targets() 正是 tx_tick 每 20ms 调用一次的地方，时机正确。
    auto step = [this](int raw, double & carry) -> int {
        return dither_step(raw, carry);
      };
    return {step(left_, carry_left_), step(right_, carry_right_)};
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
    // 限幅后过死区补偿（只做「抬升/保留」，抖振在 targets() 里做）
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
    // 同时清空抖振余量：否则停车后残留的 carry 会让下一次起步
    // 头几帧多发脉冲，表现为「停稳后又抽一下」。
    carry_left_ = carry_right_ = 0.0;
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
    carry_left_ = carry_right_ = 0.0;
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
    carry_left_ = carry_right_ = 0.0;
    return true;
  }

private:
  // 轮速死区补偿（在 update_from_twist 里调用，只做「抬升」不做抖振）。
  //
  // 不开抖振时（旧行为）：(floor, deadband) 抬到 deadband，符号不变。
  // 后果：0~110mm/s 的指令全部塌缩成 110，转角分辨率被锁死在
  //   w_min = 110/(track/2)（car_v3 track=324 时为 0.679 rad/s），
  //   6Hz 控制下每一决策步就是 10°。目标在侧方/后方时，
  //   车不能倒车（min_vel_x=0）又无法原地转，只能边走边转画大弧
  //   —— 实测侧向目标的实际路程是直线的 9.8 倍、横向偏离 2m。
  //
  // 开抖振时：这里【保留】原始目标值（低于死区也不抬升），
  //   真正的「满幅/0 交替」放到 targets() 里按 50Hz 下发节奏做。
  //   见 dither_step()。
  int deadband(int value)
  {
    if (deadband_mmps_ <= 0.0 || value == 0) {
      return value;
    }
    const double mag = std::abs(value);
    if (mag < deadband_floor_mmps_) {
      carry_left_ = carry_right_ = 0.0;
      return 0;
    }
    if (mag < deadband_mmps_) {
      if (dither_enabled_) {
        // 保留原始值，交给 targets() 按占空比输出
        return value;
      }
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 15000,
        "轮速 %dmm/s 落在死区，已抬到 ±%.0f（死区补偿）", value, deadband_mmps_);
      return static_cast<int>(deadband_mmps_) * (value > 0 ? 1 : -1);
    }
    return value;
  }

  // 抖振单步：给定原始目标轮速，决定这一帧发满幅还是 0。
  //
  // carry 记录「本该发出但还没发出」的轮速累积量（单位 mm/s·帧）。
  // 每帧累加 |raw|；累积到 >= deadband 就发一次满幅脉冲并扣减。
  //   长期平均 = |raw|，而每个脉冲都是真实能让轮子转起来的死区值。
  // 下行 50Hz、死区 110mm/s 时：
  //   raw=27.5  → 平均 4 帧发一次（等效 27.5mm/s）
  //   raw=55    → 平均 2 帧发一次
  //   raw=110   → 每帧都发（等价于不抖振）
  int dither_step(int raw, double & carry) const
  {
    if (deadband_mmps_ <= 0.0) {
      return raw;
    }
    const double mag = std::abs(raw);
    if (mag == 0.0) {
      carry = 0.0;
      return 0;
    }
    if (mag >= deadband_mmps_) {
      carry = 0.0;
      return raw;   // 已经够快，原样发
    }
    carry += mag;
    if (carry >= deadband_mmps_) {
      carry -= deadband_mmps_;
      // 防止长时间累积导致连发（例如 raw 极小时）
      if (carry > deadband_mmps_) {
        carry = deadband_mmps_;
      }
      return static_cast<int>(deadband_mmps_) * (raw > 0 ? 1 : -1);
    }
    return 0;
  }

  rclcpp::Node * node_;
  double track_mm_;
  int max_mmps_;
  double timeout_s_;
  double stall_grace_s_;
  double deadband_mmps_;
  double deadband_floor_mmps_;
  bool dither_enabled_ = false;
  // 左右轮各自的抖振累积量（mm/s·帧）。mutable：targets() 是 const 但
  // 要推进抖振状态。
  mutable double carry_left_ = 0.0;
  mutable double carry_right_ = 0.0;
  mutable std::mutex m_;
  int left_ = 0;
  int right_ = 0;
  std::optional<double> last_cmd_time_;
  bool expired_ = false;
  std::optional<double> not_allowed_since_;
};

}  // namespace cerberus_chassis_cpp
