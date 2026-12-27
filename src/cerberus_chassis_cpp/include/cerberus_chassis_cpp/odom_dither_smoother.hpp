// OdomDitherSmoother
// M3 影子：抖振感知的里程计速度平滑（只对照，不替换 OdomIntegrator 输出）。
//
// 抖振会把轮速打成 110/0 方波，直接积分/发布会让 /odom twist 剧烈抖动。
// 这里按时间窗滑动平均（默认 0.35s），并保留全部原始值供诊断对比：
//   odom_raw_*     —— 原始测量
//   odom_smooth_*  —— 平滑后
//   odom_stall     —— 有目标却没动的堵转判定
// 影子阶段节点不替换 /odom，仅把两组数值写进 /diagnostics。
#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <mutex>
#include <optional>
#include <utility>

namespace cerberus_chassis_cpp
{

class OdomDitherSmoother
{
public:
  struct Config
  {
    bool enabled = false;
    bool shadow = true;
    double window_s = 0.35;
    double stop_timeout_s = 0.4;
    double stall_timeout_s = 0.8;
    double stall_eps_mmps = 5.0;
    double prior_weight = 0.0;
  };

  struct Output
  {
    double raw_left = 0.0, raw_right = 0.0;
    double smooth_left = 0.0, smooth_right = 0.0;
    double raw_v = 0.0, raw_w = 0.0;
    double smooth_v = 0.0, smooth_w = 0.0;
    bool dither_active = false;
    bool stall = false;
  };

  OdomDitherSmoother(const Config & cfg, double track_mm)
  : cfg_(cfg), track_m_(track_mm / 1000.0) {}

  // 每帧上行调用。meas_* 为固件上报实测轮速，eff_* 为本帧实际下发值
  // （IntentSnapshot::effective_*），dither_active 为当前抖振开关。
  Output update(int meas_left, int meas_right, int eff_left, int eff_right,
    bool dither_active, bool motion_allowed, double now_s)
  {
    std::lock_guard<std::mutex> lk(m_);
    Output out;
    out.dither_active = dither_active;
    const double ml = meas_left;
    const double mr = meas_right;
    out.raw_left = ml;
    out.raw_right = mr;
    out.raw_v = (ml + mr) / 2000.0;
    out.raw_w = (mr - ml) / 1000.0 / track_m_;

    if (!motion_allowed) {
      clear_locked();
      last_ = out;
      return out;
    }
    if (!dither_active) {
      // 非抖振：直通，平滑输出与原始一致
      clear_locked();
      out.smooth_left = ml;
      out.smooth_right = mr;
      out.smooth_v = out.raw_v;
      out.smooth_w = out.raw_w;
      last_ = out;
      return out;
    }

    const bool eff_zero = (eff_left == 0 && eff_right == 0);
    const bool meas_zero =
      (std::abs(meas_left) <= cfg_.stall_eps_mmps &&
      std::abs(meas_right) <= cfg_.stall_eps_mmps);

    // 停车清窗：目标为 0 且实测持续为 0 超 stop_timeout
    if (eff_zero && meas_zero) {
      if (!stop_since_) {
        stop_since_ = now_s;
      }
      if (now_s - *stop_since_ >= cfg_.stop_timeout_s) {
        clear_locked();
        last_ = out;
        return out;
      }
    } else {
      stop_since_.reset();
    }

    // 堵转：有目标（eff 非零）且允许运动，实测持续≈0 超 stall_timeout
    if (!eff_zero && meas_zero) {
      if (!stall_since_) {
        stall_since_ = now_s;
      }
      if (now_s - *stall_since_ >= cfg_.stall_timeout_s) {
        out.stall = true;
        out.smooth_left = out.smooth_right = 0.0;
        last_ = out;
        out.smooth_v = out.smooth_w = 0.0;
        return out;
      }
    } else {
      stall_since_.reset();
    }

    // 时间窗滑动平均
    buf_.push_back(Sample{now_s, ml, mr, static_cast<double>(eff_left), static_cast<double>(eff_right)});
    while (!buf_.empty() && now_s - buf_.front().t > cfg_.window_s) {
      buf_.pop_front();
    }
    double sl = 0.0, sr = 0.0, el = 0.0, er = 0.0;
    for (const auto & s : buf_) {
      sl += s.l;
      sr += s.r;
      el += s.el;
      er += s.er;
    }
    const double n = static_cast<double>(buf_.size());
    sl /= n;
    sr /= n;
    el /= n;
    er /= n;

    // 【步 12/M3-B2】有界指令先验：prior_weight>0 时，仅当实测均值与
    // 同窗下发值一致（同向且 ±50%，或先验幅值 <30mm/s）时才小权重混合；
    // 堵转 / 偏离大时不混合（权重归 0），避免伪造运动。默认 weight=0 无行为变化。
    if (cfg_.prior_weight > 0.0) {
      const double w = std::min(0.5, cfg_.prior_weight);
      const auto consistent = [](double meas, double prior) -> bool {
          if (std::abs(prior) < 30.0) return true;
          if ((meas > 0.0) != (prior > 0.0)) return false;
          return std::abs(meas - prior) <= 0.5 * std::abs(prior);
        };
      if (consistent(sl, el) && consistent(sr, er)) {
        sl = (1.0 - w) * sl + w * el;
        sr = (1.0 - w) * sr + w * er;
      }
    }
    out.smooth_left = sl;
    out.smooth_right = sr;
    out.smooth_v = (sl + sr) / 2000.0;
    out.smooth_w = (sr - sl) / 1000.0 / track_m_;
    last_ = out;
    return out;
  }

  // 最近一次输出（诊断读取用）。线程安全。
  Output snapshot() const
  {
    std::lock_guard<std::mutex> lk(m_);
    return last_;
  }

private:
  void clear_locked()
  {
    buf_.clear();
    stop_since_.reset();
    stall_since_.reset();
  }

  struct Sample
  {
    double t;
    double l;
    double r;
    double el;   // 【步 12】同窗内的下发值（先验用）
    double er;
  };

  Config cfg_;
  double track_m_;
  mutable std::mutex m_;
  std::deque<Sample> buf_;
  std::optional<double> stop_since_;
  std::optional<double> stall_since_;
  Output last_;
};

}  // namespace cerberus_chassis_cpp
