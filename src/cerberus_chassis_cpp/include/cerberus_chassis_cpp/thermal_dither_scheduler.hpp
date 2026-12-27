// ThermalDitherScheduler
// M2a 影子：一阶热模型 + 抖振脉冲频率/降额调度（只算不生效）。
//
// 没有电机温度/电流传感器（M2b 才加），这里用软件热模型估算：
//   一阶模型：T += dt * (P / C - T / (R * C))
//   P = 脉冲能量项（幅值²比例 × 脉冲频率） + 连续项 + 堵转系数
//   T 分档 OK / WARN / DERATE / LIMIT，带迟滞。
// 影子阶段只输出 effective_target / derate_ratio / thermal_state 进诊断，
// 不修改实际下发（enabled=false 或 shadow=true 时）。
#pragma once

#include <algorithm>
#include <cmath>
#include <mutex>
#include <string>

namespace cerberus_chassis_cpp
{

class ThermalDitherScheduler
{
public:
  struct Config
  {
    bool enabled = false;
    bool shadow = true;
    double cool_tau_s = 120.0;          // 冷却时间常数
    double pulse_energy = 1.0;          // 单脉冲能量系数
    double continuous_loss = 0.15;      // 连续运行损耗系数
    double warm_threshold = 20.0;       // 温升阈值（相对环境，归一化）
    double warn_threshold = 30.0;
    double derate_threshold = 40.0;
    double limit_threshold = 50.0;
    int min_pulse_interval_frames = 0;  // >0 时限制脉冲最小间隔帧数（50Hz 下）
    double stall_timeout_s = 0.8;
    double battery_vref = 12.3;         // 电压归一化参考
  };

  struct Output
  {
    std::string thermal_state = "OK";
    double thermal_est = 0.0;
    double derate_ratio = 1.0;
    double pulse_rate_hz = 0.0;
    int effective_left = 0;
    int effective_right = 0;
    double stall_proxy = 0.0;
  };

  explicit ThermalDitherScheduler(const Config & cfg)
  : cfg_(cfg) {}

  // 50Hz tx 调用：传入本帧实际下发的目标（effective）、原始目标（raw）、
  // 电池电压与是否在动，返回本帧调度输出（影子阶段只用于诊断）。
  Output step(int raw_left, int raw_right, int eff_left, int eff_right,
    bool dither_active, double battery_v, bool meas_zero, double now_s)
  {
    std::lock_guard<std::mutex> lk(m_);
    if (dt_prev_ < 0.0) {
      dt_prev_ = now_s;
    }
    const double dt = std::max(0.0, now_s - dt_prev_);
    dt_prev_ = now_s;

    // 电能缩放：电压越低同样目标耗能越大（P ∝ V^-2 的线性近似）
    double v_scale = 1.0;
    if (battery_v > 6.0 && cfg_.battery_vref > 6.0) {
      const double r = cfg_.battery_vref / battery_v;
      v_scale = r * r;
    }

    // 堵转代理：有指令但实测为 0，按时长累积
    const bool has_target = (raw_left != 0 || raw_right != 0);
    if (has_target && meas_zero) {
      stall_s_ += dt;
    } else {
      stall_s_ = 0.0;
    }
    const double stall_factor = std::min(3.0, 1.0 + stall_s_ / 1.0);
    const bool stall_flag = stall_s_ >= cfg_.stall_timeout_s;

    // 本帧耗能：抖振脉冲按幅值²、连续项按幅值
    double p_mag = 0.0;
    if (dither_active) {
      if (eff_left != 0 || eff_right != 0) {
        const double a = (std::abs(eff_left) + std::abs(eff_right)) / 2.0;
        const double rel = a / 110.0;   // 归一化到死区幅值
        p_mag += cfg_.pulse_energy * rel * rel;
        ++pulses_;
      }
    } else {
      const double a = (std::abs(eff_left) + std::abs(eff_right)) / 2.0;
      p_mag += cfg_.continuous_loss * (a / 110.0);
    }
    p_mag *= stall_factor * v_scale;

    // 一阶热模型：dT/dt = P - T/tau
    const double alpha = (cfg_.cool_tau_s > 0.0) ? (1.0 - std::exp(-dt / cfg_.cool_tau_s)) : 1.0;
    temp_ = temp_ + alpha * (p_mag * cfg_.cool_tau_s - temp_);
    temp_ = std::max(0.0, temp_);

    // 分档 + 迟滞（回差 2 单位）
    if (temp_ >= cfg_.limit_threshold) {
      state_ = State::LIMIT;
    } else if (temp_ >= cfg_.derate_threshold) {
      if (state_ != State::LIMIT) {
        state_ = State::DERATE;
      }
      if (state_ == State::LIMIT && temp_ < cfg_.limit_threshold - 2.0) {
        state_ = State::DERATE;
      }
    } else if (temp_ >= cfg_.warn_threshold) {
      if (state_ == State::OK) {
        state_ = State::WARN;
      } else if (state_ == State::DERATE && temp_ < cfg_.derate_threshold - 2.0) {
        state_ = State::WARN;
      } else if (state_ == State::LIMIT && temp_ < cfg_.limit_threshold - 2.0) {
        state_ = State::DERATE;
      }
    } else if (state_ != State::OK && temp_ < cfg_.warn_threshold - 2.0) {
      state_ = State::OK;
    }

    double derate = 1.0;
    switch (state_) {
      case State::OK: derate = 1.0; break;
      case State::WARN: derate = 0.85; break;
      case State::DERATE: derate = 0.6; break;
      case State::LIMIT: derate = 0.35; break;
    }

    // 影子阶段：不修改实际下发，只在诊断里给出「若启用会是什么」
    Output out;
    out.thermal_est = temp_;
    out.derate_ratio = derate;
    out.thermal_state = state_name();
    out.stall_proxy = stall_s_;
    out.pulse_rate_hz = pulse_rate_hz(now_s);
    out.effective_left = static_cast<int>(raw_left * derate);
    out.effective_right = static_cast<int>(raw_right * derate);
    out.effective_left = eff_left;   // 影子不改实际值
    out.effective_right = eff_right;
    (void)stall_flag;
    return out;
  }

  Output snapshot() const
  {
    std::lock_guard<std::mutex> lk(m_);
    Output out;
    out.thermal_est = temp_;
    out.derate_ratio = 1.0;
    switch (state_) {
      case State::OK: out.derate_ratio = 1.0; break;
      case State::WARN: out.derate_ratio = 0.85; break;
      case State::DERATE: out.derate_ratio = 0.6; break;
      case State::LIMIT: out.derate_ratio = 0.35; break;
    }
    out.thermal_state = state_name();
    out.stall_proxy = stall_s_;
    return out;
  }

private:
  enum class State { OK, WARN, DERATE, LIMIT };

  std::string state_name() const
  {
    switch (state_) {
      case State::OK: return "OK";
      case State::WARN: return "WARN";
      case State::DERATE: return "DERATE";
      case State::LIMIT: return "LIMIT";
    }
    return "OK";
  }

  double pulse_rate_hz(double now_s)
  {
    if (now_s - rate_start_ > 1.0) {
      rate_ = pulses_ / (now_s - rate_start_);
      pulses_ = 0;
      rate_start_ = now_s;
    }
    return rate_;
  }

  Config cfg_;
  mutable std::mutex m_;
  double temp_ = 0.0;
  double dt_prev_ = -1.0;
  State state_ = State::OK;
  double stall_s_ = 0.0;
  double pulses_ = 0.0;
  double rate_ = 0.0;
  double rate_start_ = 0.0;
};

}  // namespace cerberus_chassis_cpp
