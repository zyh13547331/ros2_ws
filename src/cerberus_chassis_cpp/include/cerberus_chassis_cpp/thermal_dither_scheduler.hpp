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
    // 【2026-12-29 步 10 重标】阈值单位 = 模型温升单位。模型稳态
    //   T_ss = P_nominal * cool_tau_s（满幅脉冲、无堵转、参考电压下
    //   P_nominal = pulse_energy，默认 1*120 = 120）。
    // 5 分钟连续 dither 实测（BASELINE §7）温度曲线 = 120*(1-exp(-t/120))，
    // 300s 到 109，与模型一致。因此阈值按稳态比例定：
    //   warn 0.55*T_ss ≈ 66（≈95s 连续 dither）
    //   derate 0.75*T_ss ≈ 90（≈148s）
    //   limit 0.90*T_ss ≈ 108（≈276s）
    // 旧默认值 20/30/40/50 只有稳态的 1/6~1/2，实车 45s 就 WARN、75s 就 LIMIT。
    double warm_threshold = 33.0;       // 预留（未使用分档）
    double warn_threshold = 66.0;
    double derate_threshold = 90.0;
    double limit_threshold = 108.0;
    int min_pulse_interval_frames = 0;  // >0 时限制脉冲最小间隔帧数（50Hz 下）
    double stall_timeout_s = 0.8;
    double battery_vref = 12.3;         // 电压归一化参考
    double deadband_mmps = 110.0;       // 归一化与降额下限用的轮速死区
    int pulse_frames = 1;               // 抖振脉冲宽度（帧），与 wheel_dither_pulse_frames 一致
    double derate_floor_ratio = 1.0;    // 降额后幅值下限 = deadband * 该系数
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
    // 建议的脉冲间隔（帧）：降额主要靠拉长脉冲间隔实现，不动脉冲幅值。
    int pulse_gap_frames = 0;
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
        const double rel = a / dband();   // 归一化到死区幅值
        p_mag += cfg_.pulse_energy * rel * rel;
        ++pulses_;
      }
    } else {
      const double a = (std::abs(eff_left) + std::abs(eff_right)) / 2.0;
      p_mag += cfg_.continuous_loss * (a / dband());
    }
    p_mag *= stall_factor * v_scale;

    // 一阶热模型：dT/dt = P - T/tau
    const double alpha = (cfg_.cool_tau_s > 0.0) ? (1.0 - std::exp(-dt / cfg_.cool_tau_s)) : 1.0;
    temp_ = temp_ + alpha * (p_mag * cfg_.cool_tau_s - temp_);
    temp_ = std::max(0.0, temp_);

    // 分档 + 迟滞（回差取稳态的 2%，至少 1 个单位；旧代码写死 2.0）
    const double hyst = std::max(1.0, 0.02 * std::max(1e-6,
      cfg_.pulse_energy * cfg_.cool_tau_s));
    if (temp_ >= cfg_.limit_threshold) {
      state_ = State::LIMIT;
    } else if (temp_ >= cfg_.derate_threshold) {
      if (state_ != State::LIMIT) {
        state_ = State::DERATE;
      }
      if (state_ == State::LIMIT && temp_ < cfg_.limit_threshold - hyst) {
        state_ = State::DERATE;
      }
    } else if (temp_ >= cfg_.warn_threshold) {
      if (state_ == State::OK) {
        state_ = State::WARN;
      } else if (state_ == State::DERATE && temp_ < cfg_.derate_threshold - hyst) {
        state_ = State::WARN;
      } else if (state_ == State::LIMIT && temp_ < cfg_.limit_threshold - hyst) {
        state_ = State::DERATE;
      }
    } else if (state_ != State::OK && temp_ < cfg_.warn_threshold - hyst) {
      state_ = State::OK;
    }

    const double derate = derate_for(state_);

    // 影子阶段：本结构只给「若启用会是什么」，是否采用由调用方决定
    Output out;
    out.thermal_est = temp_;
    out.derate_ratio = derate;
    out.thermal_state = state_name();
    out.stall_proxy = stall_s_;
    out.pulse_rate_hz = pulse_rate_hz(now_s);
    out.pulse_gap_frames = gap_frames(derate);
    // 【2026-12-29】降额后幅值不得低于死区（否则脉冲掉进死区 → 轮不转 →
    // 堵转因子再把模型推高 → 死锁在 LIMIT，2026-12-27 实测现象）
    out.effective_left = apply_derate(raw_left, derate);
    out.effective_right = apply_derate(raw_right, derate);
    (void)eff_left;
    (void)eff_right;
    (void)stall_flag;
    return out;
  }

  Output snapshot() const
  {
    std::lock_guard<std::mutex> lk(m_);
    Output out;
    out.thermal_est = temp_;
    out.derate_ratio = derate_for(state_);
    out.thermal_state = state_name();
    out.stall_proxy = stall_s_;
    out.pulse_gap_frames = gap_frames(out.derate_ratio);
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

  double dband() const {return std::max(1.0, cfg_.deadband_mmps);}

  static double derate_for(State s)
  {
    switch (s) {
      case State::OK: return 1.0;
      case State::WARN: return 0.85;
      case State::DERATE: return 0.6;
      case State::LIMIT: return 0.35;
    }
    return 1.0;
  }

  // 降额后的目标幅值：|raw| < 死区（抖振区间）时原样返回 —— 那一段本来就
  // 靠「满幅脉冲 + 占空比」表达平均值，砍幅值等于把脉冲砍进死区；
  // 限幅改由 gap_frames() 拉长间隔承担。|raw| >= 死区时按比例降额，
  // 但下限钳到 deadband * derate_floor_ratio。
  int apply_derate(int raw, double derate) const
  {
    if (raw == 0 || derate >= 1.0) {
      return raw;
    }
    const double mag = std::abs(raw);
    if (mag < dband()) {
      return raw;
    }
    const double floor_mmps = cfg_.deadband_mmps * cfg_.derate_floor_ratio;
    const double v = std::max(mag * derate, floor_mmps);
    return static_cast<int>(std::lround(v)) * (raw > 0 ? 1 : -1);
  }

  // 拉长脉冲间隔：平均占空比 = pulse/(pulse+gap) ≈ derate
  int gap_frames(double derate) const
  {
    if (derate >= 1.0 || cfg_.pulse_frames <= 0) {
      return 0;
    }
    const double g = cfg_.pulse_frames * (1.0 / derate - 1.0);
    return std::max(0, static_cast<int>(std::lround(g)));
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
