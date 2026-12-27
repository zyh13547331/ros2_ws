// Publishers
// 上行帧 -> ROS 消息（imu / gps / battery / ultrasonic）。
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "cerberus_chassis_cpp/protocol.hpp"

namespace cerberus_chassis_cpp
{

class Publishers
{
public:
  Publishers(rclcpp::Node * node, double imu_yaw_sign)
  : node_(node), imu_yaw_sign_(imu_yaw_sign)
  {
    pub_imu_ = node_->create_publisher<sensor_msgs::msg::Imu>("imu", 10);
    pub_gps_ = node_->create_publisher<sensor_msgs::msg::NavSatFix>("gps/fix", 10);
    pub_us_l_ = node_->create_publisher<sensor_msgs::msg::Range>("ultrasonic/left", 10);
    pub_us_c_ = node_->create_publisher<sensor_msgs::msg::Range>("ultrasonic/center", 10);
    pub_us_r_ = node_->create_publisher<sensor_msgs::msg::Range>("ultrasonic/right", 10);
    pub_batt_ = node_->create_publisher<sensor_msgs::msg::BatteryState>("battery_state", 10);
  }

  void publish_imu(const UpFrame & f, const rclcpp::Time & stamp)
  {
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = stamp;
    imu.header.frame_id = "imu_link";
    // 固件 yaw 方向与 ROS/REP-103 相反（实测：发 +1.2rad/s 左转，IMU 角速度为负），
    // 统一乘上符号，保证与 odom 一致
    const auto q = euler_to_quat(f.roll, f.pitch, f.yaw * imu_yaw_sign_);
    imu.orientation.x = q[0];
    imu.orientation.y = q[1];
    imu.orientation.z = q[2];
    imu.orientation.w = q[3];

    // yaw 差分得到角速度（一阶低通），EKF 需要 angular_velocity
    const double yaw_rad = f.yaw * imu_yaw_sign_ * M_PI / 180.0;
    const double now_s = stamp.seconds();
    if (last_yaw_time_) {
      const double dt = now_s - *last_yaw_time_;
      if (dt > 1e-4 && dt < 0.5) {
        double dyaw = yaw_rad - *last_yaw_;
        while (dyaw > M_PI) {dyaw -= 2.0 * M_PI;}
        while (dyaw < -M_PI) {dyaw += 2.0 * M_PI;}
        yaw_rate_ += 0.3 * (dyaw / dt - yaw_rate_);
      }
    }
    last_yaw_ = yaw_rad;
    last_yaw_time_ = now_s;
    imu.angular_velocity.z = yaw_rate_;

    // 协方差：roll/pitch 与加速度不可信，yaw 可用，角速度只有 z
    imu.orientation_covariance = {1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 0.01};
    imu.angular_velocity_covariance = {1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 0.02};
    imu.linear_acceleration_covariance = {1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 1e6};
    // 固件报 IMU 过期时这一步发的是「冻结的旧值」，带 0.01 方差进 EKF 会把
    // 航向钉死。按 REP-145 首元素置 -1 表示不可用，robot_localization 会跳过。
    if (f.flags & FLAG_IMU_STALE) {
      imu.orientation_covariance[0] = -1.0;
      imu.angular_velocity_covariance[0] = -1.0;
      last_yaw_.reset();       // 断流后重新起算，避免跳变
      last_yaw_time_.reset();
      yaw_rate_ = 0.0;
    }
    pub_imu_->publish(imu);
  }

  void publish_gps(const UpFrame & f, const rclcpp::Time & stamp)
  {
    if (f.gps_fix == 0) {
      return;   // 无定位时不发布
    }
    sensor_msgs::msg::NavSatFix gps;
    gps.header.stamp = stamp;
    gps.header.frame_id = "gps_link";
    gps.latitude = f.latitude;
    gps.longitude = f.longitude;
    gps.altitude = f.altitude;
    // gps_fix=1 单点 -> STATUS_FIX；2 差分 -> STATUS_SBAS_FIX
    gps.status.status = (f.gps_fix == 1) ?
      sensor_msgs::msg::NavSatStatus::STATUS_FIX :
      sensor_msgs::msg::NavSatStatus::STATUS_SBAS_FIX;
    gps.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
    pub_gps_->publish(gps);
  }

  void publish_battery(const UpFrame & f, const rclcpp::Time & stamp)
  {
    // 固件 batt_mv=0 表示采样未就绪，此时只发 present=False
    sensor_msgs::msg::BatteryState msg;
    msg.header.stamp = stamp;
    // 【P3】与整车其他消息统一用 base_footprint（URDF 根 link）
    msg.header.frame_id = "base_footprint";
    const auto voltage = f.batt_voltage_v();
    const auto percent = f.batt_percent();
    msg.present = voltage.has_value();
    msg.voltage = voltage ? static_cast<float>(*voltage) : std::nanf("");
    msg.percentage = percent ? static_cast<float>(*percent) / 100.0f : std::nanf("");
    if (msg.present) {
      msg.cell_voltage = {static_cast<float>(*voltage)};
      msg.power_supply_technology =
        sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_LION;
      // 只有电压，没有电流传感器，不可判定充/放电
      msg.power_supply_status =
        sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
      msg.power_supply_health =
        sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_GOOD;
    } else {
      msg.power_supply_status =
        sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
      msg.power_supply_health =
        sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
    }
    pub_batt_->publish(msg);
  }

  void publish_ultrasonic(const UpFrame & f, const rclcpp::Time & stamp)
  {
    // frame_id 必须与 URDF 里的 link 名一致（ultrasonic_*_link），否则 TF 接不上
    publish_one_range(pub_us_l_, f.us_left, "ultrasonic_left_link", stamp);
    publish_one_range(pub_us_c_, f.us_center, "ultrasonic_center_link", stamp);
    publish_one_range(pub_us_r_, f.us_right, "ultrasonic_right_link", stamp);
  }

private:
  void publish_one_range(
    const rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr & pub,
    int distance_cm, const std::string & frame_id, const rclcpp::Time & stamp)
  {
    if (distance_cm == US_INVALID) {
      return;   // 0xFFFF 表示该路无有效读数
    }
    sensor_msgs::msg::Range msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id;
    msg.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
    msg.field_of_view = 0.26f;
    msg.min_range = 0.02f;
    msg.max_range = 4.0f;
    msg.range = static_cast<float>(distance_cm) / 100.0f;
    pub->publish(msg);
  }

  // 欧拉角(度) -> 四元数，返回 {x, y, z, w}
  static std::array<double, 4> euler_to_quat(double roll, double pitch, double yaw)
  {
    roll *= M_PI / 180.0;
    pitch *= M_PI / 180.0;
    yaw *= M_PI / 180.0;
    const double cy = std::cos(yaw * 0.5), sy = std::sin(yaw * 0.5);
    const double cp = std::cos(pitch * 0.5), sp = std::sin(pitch * 0.5);
    const double cr = std::cos(roll * 0.5), sr = std::sin(roll * 0.5);
    return {
      sr * cp * cy - cr * sp * sy,
      cr * sp * cy + sr * cp * sy,
      cr * cp * sy - sr * sp * cy,
      cr * cp * cy + sr * sp * sy,
    };
  }

  rclcpp::Node * node_;
  double imu_yaw_sign_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr pub_gps_;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr pub_us_l_, pub_us_c_, pub_us_r_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr pub_batt_;
  std::optional<double> last_yaw_;
  std::optional<double> last_yaw_time_;
  double yaw_rate_ = 0.0;
};

}  // namespace cerberus_chassis_cpp
