// Diagnostics
// 1Hz 诊断聚合：底盘状态/故障/序号恢复等 -> diagnostic_msgs。
#pragma once

#include <cstdint>
#include <mutex>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "cerberus_chassis_cpp/protocol.hpp"
#include "cerberus_chassis_cpp/serial_link.hpp"
#include "cerberus_chassis_cpp/safety_manager.hpp"
#include "cerberus_chassis_cpp/velocity_intent.hpp"
#include "cerberus_chassis_cpp/deadband_estimator.hpp"
#include "cerberus_chassis_cpp/odom_dither_smoother.hpp"
#include "cerberus_chassis_cpp/thermal_dither_scheduler.hpp"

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

  // 影子模块接入（都可空：不在影子/未启用时传 nullptr）
  void set_deadband_estimator(const DeadbandEstimator * e) {deadband_est_ = e;}
  void set_odom_smoother(const OdomDitherSmoother * s) {odom_smooth_ = s;}
  void set_thermal_scheduler(const ThermalDitherScheduler * t) {thermal_ = t;}

  // 每帧上行帧到达时调用：缓存最新帧，并在状态/故障码变化时留日志
  //
  // 【CT-2】on_frame() 在串口接收线程、publish() 在 executor 线程，
  // 跨线程读写 UpFrame（60 字节）必须用同一把锁保护。
  void on_frame(const UpFrame & f)
  {
    int prev_state = 0;
    int prev_flags = 0;
    int prev_fault = 0;
    {
      std::lock_guard<std::mutex> lk(m_);
      prev_state = last_state_;
      prev_flags = last_flags_;
      prev_fault = last_fault_code_;
      last_frame_ = f;
      last_state_ = f.state;
      last_flags_ = f.flags;
      last_fault_code_ = f.fault_code;
    }
    // 日志放在锁外，避免持锁做 I/O
    if (f.state != prev_state) {
      RCLCPP_INFO(
        node_->get_logger(), "chassis state -> %s (flags=%s)",
        f.state_name().c_str(), or_dash(f.flag_names()).c_str());
    }
    if (f.flags != prev_flags) {
      RCLCPP_INFO(
        node_->get_logger(), "chassis flags -> %s (state=%s)",
        or_dash(f.flag_names()).c_str(), f.state_name().c_str());
    }
    if (f.fault_code != prev_fault && f.fault_code != 0) {
      RCLCPP_ERROR(
        node_->get_logger(), "chassis fault: %s (reset_reason=%s)",
        fault_name(f.fault_code).c_str(), reset_name(f.reset_reason).c_str());
    }
  }

  // 最近一帧上行（线程安全拷贝）：供影子模块在定时器里取电池电压等。
  std::optional<UpFrame> last_frame_copy() const
  {
    std::lock_guard<std::mutex> lk(m_);
    return last_frame_;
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
    const IntentSnapshot snap = intent_.snapshot();
    values.emplace_back("target_left_mmps", std::to_string(snap.raw_left));
    values.emplace_back("target_right_mmps", std::to_string(snap.raw_right));
    values.emplace_back("effective_left_mmps", std::to_string(snap.effective_left));
    values.emplace_back("effective_right_mmps", std::to_string(snap.effective_right));
    values.emplace_back("dither_active", fmt_bool(snap.dither_active));
    values.emplace_back("tx_seq", std::to_string(snap.tx_seq));
    // 下行序号，可判断 20ms 定时器是否还在跑
    values.emplace_back("down_seq", std::to_string(serial_.seq().value()));

    // ---- 影子模块（M1/M2a/M3）：只读快照，不改变任何行为 ----
    if (deadband_est_ != nullptr) {
      const auto s = deadband_est_->snapshot();
      values.emplace_back("deadband_est_left_mmps", fmt_double(s.left_mmps, 1));
      values.emplace_back("deadband_est_right_mmps", fmt_double(s.right_mmps, 1));
      values.emplace_back("deadband_conf", fmt_double(s.conf, 2));
      values.emplace_back("possible_stall", fmt_bool(s.possible_stall));
    }
    if (odom_smooth_ != nullptr) {
      const auto s = odom_smooth_->snapshot();
      values.emplace_back("odom_raw_left", fmt_double(s.raw_left, 1));
      values.emplace_back("odom_raw_right", fmt_double(s.raw_right, 1));
      values.emplace_back("odom_smooth_left", fmt_double(s.smooth_left, 1));
      values.emplace_back("odom_smooth_right", fmt_double(s.smooth_right, 1));
      values.emplace_back("odom_dither_active", fmt_bool(s.dither_active));
      values.emplace_back("odom_stall", fmt_bool(s.stall));
    }
    if (thermal_ != nullptr) {
      const auto s = thermal_->snapshot();
      values.emplace_back("thermal_state", s.thermal_state);
      values.emplace_back("thermal_est", fmt_double(s.thermal_est, 2));
      values.emplace_back("derate_ratio", fmt_double(s.derate_ratio, 2));
      values.emplace_back("stall_proxy", fmt_double(s.stall_proxy, 2));
      // 【2026-12-29】降额改为拉长脉冲间隔后的建议帧数（E4 观测用）
      values.emplace_back("thermal_gap", std::to_string(s.pulse_gap_frames));
    }

    // 【CT-2】在锁内拷一份快照再解锁组消息，避免持锁做序列化/发布
    std::optional<UpFrame> frame_copy;
    {
      std::lock_guard<std::mutex> lk(m_);
      frame_copy = last_frame_;
    }

    int level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    std::string message;
    if (!frame_copy) {
      message = "no uplink frame received yet";   // 一帧上行都没收到：查串口/波特率/接线
    } else {
      const UpFrame & f = *frame_copy;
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
  const DeadbandEstimator * deadband_est_ = nullptr;
  const OdomDitherSmoother * odom_smooth_ = nullptr;
  const ThermalDitherScheduler * thermal_ = nullptr;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_;
  mutable std::mutex m_;
  std::optional<UpFrame> last_frame_;
  int last_state_ = -1;
  int last_fault_code_ = -1;
  int last_flags_ = -1;
};

}  // namespace cerberus_chassis_cpp
