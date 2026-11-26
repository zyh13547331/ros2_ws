// OdomIntegrator
// 差速里程计积分：速度限幅 + 中位数滤波 + 尖峰丢弃，输出位姿与 TF。
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "cerberus_chassis_cpp/util.hpp"

namespace cerberus_chassis_cpp
{

class OdomIntegrator
{
public:
  static constexpr int DEFAULT_WINDOW = 5;    // 中位数滤波窗口，100Hz 下 20~30ms 滞后
  static constexpr int SPIKE_MMPS = 100;      // 与中位数相差超过此值即计一次毛刺

  explicit OdomIntegrator(double track_mm)
  : track_m_(track_mm / 1000.0), last_time_(mono()) {}

  void reset()
  {
    x_ = y_ = theta_ = 0.0;
    last_time_ = mono();
    buf_l_.clear();
    buf_r_.clear();
    last_l_ = last_r_ = 0;
  }

  // 更新速度，返回 (v, w)；位姿已存在成员里
  std::pair<double, double> update(int speed_left_mmps, int speed_right_mmps)
  {
    const double now = mono();
    const double dt = std::min(now - last_time_, 0.1);   // 最多 100ms
    last_time_ = now;

    // 上行 speed_left/right 存在孤立尖峰，直接积分会把位置顶飞，先过一层滤波
    const auto fr = filter(speed_left_mmps, speed_right_mmps);
    const double vL = fr.first / 1000.0;
    const double vR = fr.second / 1000.0;
    const double v = (vL + vR) / 2.0;
    const double w = (vR - vL) / track_m_;

    double dx, dy, dtheta;
    if (std::abs(w) < 1e-6) {
      dx = v * dt * std::cos(theta_);
      dy = v * dt * std::sin(theta_);
      dtheta = 0.0;
    } else {
      const double R = v / w;
      dtheta = w * dt;
      dx = R * (std::sin(theta_ + dtheta) - std::sin(theta_));
      dy = -R * (std::cos(theta_ + dtheta) - std::cos(theta_));
    }
    x_ += dx;
    y_ += dy;
    // 必须把这一拍的转角加进去再归一化，否则原地转时里程计认为没转
    theta_ = std::atan2(std::sin(theta_ + dtheta), std::cos(theta_ + dtheta));
    return {v, w};
  }

  // 生成 Odometry 消息。底盘帧用 base_footprint：车体在地面的投影，
  // 与 URDF 根 link 一致，否则 TF 会出现两棵互不相连的树
  nav_msgs::msg::Odometry to_odom(const rclcpp::Time & stamp) const
  {
    nav_msgs::msg::Odometry odom;
    odom.header.frame_id = "odom";
    odom.header.stamp = stamp;
    odom.child_frame_id = "base_footprint";
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.orientation.z = std::sin(theta_ / 2);
    odom.pose.pose.orientation.w = std::cos(theta_ / 2);
    // 协方差必须显式给：全 0 会被 robot_localization 当成“完美观测”，
    // 加上固件 yaw 跨 ±180° 回绕，EKF 协方差会涨到 1e8 量级并锁死 map->odom。
    odom.pose.covariance = {
      0.02, 0.0, 0.0, 0.0, 0.0, 0.0,
      0.0, 0.02, 0.0, 0.0, 0.0, 0.0,
      0.0, 0.0, 1e3, 0.0, 0.0, 0.0,
      0.0, 0.0, 0.0, 1e3, 0.0, 0.0,
      0.0, 0.0, 0.0, 0.0, 1e3, 0.0,
      0.0, 0.0, 0.0, 0.0, 0.0, 0.05,
    };
    // twist 顺序与 pose 相同；EKF 只用 vx 与 vyaw。vyaw 方差给 0.15：
    // 平时远大于 IMU 的 0.02 不抢主导，IMU 失效（协方差 -1）时才由它兜底
    odom.twist.covariance = {
      0.02, 0.0, 0.0, 0.0, 0.0, 0.0,
      0.0, 1e3, 0.0, 0.0, 0.0, 0.0,
      0.0, 0.0, 1e3, 0.0, 0.0, 0.0,
      0.0, 0.0, 0.0, 1e3, 0.0, 0.0,
      0.0, 0.0, 0.0, 0.0, 1e3, 0.0,
      0.0, 0.0, 0.0, 0.0, 0.0, 0.15,
    };
    return odom;
  }

  geometry_msgs::msg::TransformStamped to_tf(const rclcpp::Time & stamp) const
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = "odom";
    tf.child_frame_id = "base_footprint";
    tf.transform.translation.x = x_;
    tf.transform.translation.y = y_;
    tf.transform.translation.z = 0.0;   // 平面运动
    tf.transform.rotation.z = std::sin(theta_ / 2);
    tf.transform.rotation.w = std::cos(theta_ / 2);
    return tf;
  }

  int spike_drops() const {return spike_drops_;}

private:
  // 速度预处理：硬限幅 + 中位数滤波
  std::pair<int, int> filter(int left_mmps, int right_mmps)
  {
    // 速度归零时清窗口：不让旧速度拖后腿，也避免把下次起步的加速误判成毛刺
    if (left_mmps == 0 && right_mmps == 0) {
      buf_l_.clear();
      buf_r_.clear();
      last_l_ = last_r_ = 0;
      return {0, 0};
    }
    // 超过物理上限的一定是坏数据，整帧丢弃（左右同源）
    if (std::abs(left_mmps) > CHASSIS_MAX_WHEEL_MMPS ||
      std::abs(right_mmps) > CHASSIS_MAX_WHEEL_MMPS)
    {
      ++spike_drops_;
      return {last_l_, last_r_};
    }
    buf_l_.push_back(left_mmps);
    buf_r_.push_back(right_mmps);
    if (static_cast<int>(buf_l_.size()) > DEFAULT_WINDOW) {
      buf_l_.erase(buf_l_.begin());
      buf_r_.erase(buf_r_.begin());
    }
    auto sorted_l = buf_l_;
    auto sorted_r = buf_r_;
    std::sort(sorted_l.begin(), sorted_l.end());
    std::sort(sorted_r.begin(), sorted_r.end());
    const int med_l = sorted_l[sorted_l.size() / 2];
    const int med_r = sorted_r[sorted_r.size() / 2];
    // 中位数把这一帧拉回来过也计一次毛刺，否则“未超上限的毛刺”不会被记录
    if (std::abs(left_mmps - med_l) > SPIKE_MMPS ||
      std::abs(right_mmps - med_r) > SPIKE_MMPS)
    {
      ++spike_drops_;
    }
    last_l_ = med_l;
    last_r_ = med_r;
    return {last_l_, last_r_};
  }

  double track_m_;
  double x_ = 0.0, y_ = 0.0, theta_ = 0.0;
  double last_time_;
  std::vector<int> buf_l_, buf_r_;
  int last_l_ = 0, last_r_ = 0;
  int spike_drops_ = 0;
};

}  // namespace cerberus_chassis_cpp
