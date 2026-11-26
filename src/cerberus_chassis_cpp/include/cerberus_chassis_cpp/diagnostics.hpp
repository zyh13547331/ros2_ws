// Diagnostics
// 1Hz 诊断聚合：底盘状态/故障/序号恢复等 -> diagnostic_msgs。
#pragma once

#include <cstdint>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "cerberus_chassis_cpp/protocol.hpp"
#include "cerberus_chassis_cpp/serial_link.hpp"
#include "cerberus_chassis_cpp/safety_manager.hpp"
#include "cerberus_chassis_cpp/velocity_intent.hpp"

namespace cerberus_chassis_cpp
{

class Diagnostics
{
public:
  Diagnostics(
    rclcpp::Node * node, SerialLink & serial, SafetyManager & safety,
    VelocityIntent & intent)
  : node_(node), serial_(serial), safety_(safety), intent_(intent)
  {
    pub_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", 10);
  }

  // 每帧上行帧到达时调用：缓存最新帧，并在状态/故障码变化时留日志
  void on_frame(const UpFrame & f)
  {
    last_frame_ = f;
    if (f.state != last_state_) {
      RCLCPP_INFO(
        node_->get_logger(), "chassis state -> %s (flags=%s)",
        f.state_name().c_str(), or_dash(f.flag_names()).c_str());
      last_state_ = f.state;
    }
    if (f.flags != last_flags_) {
      RCLCPP_INFO(
        node_->get_logger(), "chassis flags -> %s (state=%s)",
        or_dash(f.flag_names()).c_str(), f.state_name().c_str());
      last_flags_ = f.flags;
    }
    if (f.fault_code != last_fault_code_) {
      last_fault_code_ = f.fault_code;
      if (f.fault_code != 0) {
        RCLCPP_ERROR(
          node_->get_logger(), "chassis fault: %s (reset_reason=%s)",
          fault_name(f.fault_code).c_str(), reset_name(f.reset_reason).c_str());
      }
    }
  }

  // 定时调用（1Hz）：汇总并发布一帧诊断
  void publish()
  {
    using KV = std::pair<std::string, std::string>;
    std::vector<KV> values;
    const auto age = intent_.age();
    values.emplace_back("link_alive", fmt_bool(serial_.is_alive()));
    values.emplace_back(
      "cmd_vel_age_s", age ? fmt_double(std::round(*age * 1000) / 1000, 3) : "None");
    values.emplace_back("cmd_timeout_s", fmt_double(intent_.timeout_s(), 6));
    values.emplace_back("cmd_timeout_active", fmt_bool(intent_.expired()));
    values.emplace_back("enabled", fmt_bool(safety_.is_enabled()));
    values.emplace_back("estop_latched", fmt_bool(safety_.is_estop_latched()));
    values.emplace_back("target_left_mmps", std::to_string(intent_.left()));
    values.emplace_back("target_right_mmps", std::to_string(intent_.right()));
    // 下行序号，可判断 20ms 定时器是否还在跑
    values.emplace_back("down_seq", std::to_string(serial_.seq().value()));

    int level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    std::string message;
    if (!last_frame_) {
      message = "no uplink frame received yet";   // 一帧上行都没收到：查串口/波特率/接线
    } else {
      const UpFrame & f = *last_frame_;
      values.emplace_back("seq", std::to_string(f.seq));
      values.emplace_back("t_ms", std::to_string(f.t_ms));
      values.emplace_back("state", f.state_name());
      values.emplace_back("flags", or_dash(f.flag_names()));
      values.emplace_back("fault_code", fault_name(f.fault_code));
      values.emplace_back("reset_reason", reset_name(f.reset_reason));
      // 这两个字段只在 state=RUN 时可信：非 RUN 时固件会冻结它们
      values.emplace_back("speed_left_mmps", std::to_string(f.speed_left));
      values.emplace_back("speed_right_mmps", std::to_string(f.speed_right));
      values.emplace_back("speed_trustworthy", fmt_bool(f.motion_allowed()));
      values.emplace_back("us_age_ms", fmt_opt_int(f.us_age_ms()));
      values.emplace_back("imu_age_ms", fmt_opt_int(f.imu_age_ms()));
      values.emplace_back("gps_fix", std::to_string(f.gps_fix));
      values.emplace_back("gps_sat", std::to_string(f.gps_sat));
      values.emplace_back("batt_mv", std::to_string(f.batt_mv));      // 0 = ADC 未就绪
      values.emplace_back("batt_v", fmt_opt(f.batt_voltage_v()));
      values.emplace_back("batt_pct", fmt_opt_int(f.batt_percent()));
      values.emplace_back("rx_err_cnt", std::to_string(f.rx_err_cnt));
      values.emplace_back("tx_drop_cnt", std::to_string(f.tx_drop_cnt));

      // 判定顺序按严重程度：锁存故障 > 急停 > 失联 > 数据过期 > 正常
      if (f.fault_code != 0) {
        level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        message = "fault: " + fault_name(f.fault_code);
      } else if (f.state == STATE_ESTOP) {
        level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        message = "ESTOP latched";
      } else if (!serial_.is_alive()) {
        level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        message = "uplink timeout (link lost)";
      } else if (f.flags & FLAG_US_STALE) {
        level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        message = "ultrasonic data stale (FLAG_US_STALE)";
      } else if (f.flags & FLAG_IMU_STALE) {
        level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        message = "imu data stale (FLAG_IMU_STALE)";
      } else {
        level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        message = "ok";
      }
    }

    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = node_->get_clock()->now();
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "chassis_driver: chassis";
    st.hardware_id = "x5_stm32_chassis";
    st.level = static_cast<int8_t>(level);
    st.message = message;
    for (const auto & kv : values) {
      diagnostic_msgs::msg::KeyValue v;
      v.key = kv.first;
      v.value = kv.second;
      st.values.push_back(v);
    }
    arr.status.push_back(st);
    pub_->publish(arr);
  }

private:
  static std::string or_dash(const std::string & s) {return s.empty() ? "-" : s;}

  static std::string fault_name(uint8_t code)
  {
    static const char * kNames[] = {
      "NONE", "NMI", "HARDFAULT", "MEMMANAGE", "BUSFAULT",
      "USAGEFAULT", "STACK", "ASSERT", "IWDG_RESET", "LOOP_STALL", "SENSOR_LOST"};
    if (code < sizeof(kNames) / sizeof(kNames[0])) {
      return kNames[code];
    }
    return std::to_string(code);
  }

  static std::string reset_name(uint8_t code)
  {
    static const char * kNames[] = {"UNKNOWN", "POR", "SOFTWARE", "IWDG", "WWDG", "LOWPOWER"};
    if (code < sizeof(kNames) / sizeof(kNames[0])) {
      return kNames[code];
    }
    return std::to_string(code);
  }

  rclcpp::Node * node_;
  SerialLink & serial_;
  SafetyManager & safety_;
  VelocityIntent & intent_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_;
  std::optional<UpFrame> last_frame_;
  int last_state_ = -1;
  int last_fault_code_ = -1;
  int last_flags_ = -1;
};

}  // namespace cerberus_chassis_cpp
