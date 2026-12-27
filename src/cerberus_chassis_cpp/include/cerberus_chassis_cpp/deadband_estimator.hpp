// DeadbandEstimator
// M1 影子：轮速死区在线估计。只计算 + 写诊断，不反馈到 VelocityIntent。
//
// 估计思路（区间/保守更新）：
//   * 开抖振时，低于死区的原始目标被打成 ≤deadband 幅值的脉冲。
//     若一个时间窗内实测平均轮速 ≈ 原始目标 → 说明死区 ≤ 这一档，
//     估计值按 update_limit 缓慢下调。
//   * 若一个时间窗内几乎没有转动（实测 < stall_eps）：
//       - 累计 stall 时间，超过 stall_timeout 置 possible_stall；
//       - 连续多个窗且确实在发抖振脉冲仍不动 → 说明死区可能偏高，
//         按 update_limit 温和上调（有上限 min/max 保护）。
//   * 非抖振下低于死区的目标会被 deadband() 抬到死区再发，
//     这种数据不能用来判断死区（只用「原始目标 ≥ 死区」的成功样本）。
// 所有更新受 hold_s 限制（默认 10s 才调一次），单次最多 update_limit_mmps。
#pragma once

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>

namespace cerberus_chassis_cpp
{

class DeadbandEstimator
{
public:
  struct Config
  {
    double deadband_mmps = 110.0;   // 当前配置死区，作为初始估计
    double min_mmps = 70.0;
    double max_mmps = 200.0;
    double floor_mmps = 20.0;
    double window_s = 0.5;          // 采样时间窗
    double hold_s = 10.0;           // 两次更新之间的最小间隔
    double update_limit_mmps = 1.0; // 单次更新幅度
    double stall_eps_mmps = 15.0;   // 认为「没动」的阈值
    double stall_timeout_s = 2.0;   // 连续不动判堵转
    std::string persist_file;       // 空 = 不落盘
  };

  struct Snapshot
  {
    double left_mmps = 110.0;
    double right_mmps = 110.0;
    double conf = 0.0;
    bool possible_stall = false;
  };

  explicit DeadbandEstimator(const Config & cfg)
  : cfg_(cfg)
  {
    est_l_ = est_r_ = clamp(cfg_.deadband_mmps);
    load();
  }

  // 每个上行帧调用一次（串口接收线程）。
  // raw_* 是抖动/死区策略前的目标（IntentSnapshot::raw_*），
  // meas_* 是固件上报的实测轮速。
  void observe(int raw_left, int raw_right, int meas_left, int meas_right,
    bool motion_allowed, bool dither_active, double now_s)
  {
    std::lock_guard<std::mutex> lk(m_);
    if (!motion_allowed) {
      reset_window();
      return;
    }
    // 命令突变（换向/大幅变速）则重开窗口，避免把两个稳态混在一起
    if (has_ref_ &&
      (std::abs(raw_left - ref_raw_l_) > 10 ||
      std::abs(raw_right - ref_raw_r_) > 10))
    {
      reset_window();
    }
    if (!has_ref_) {
      has_ref_ = true;
      ref_raw_l_ = raw_left;
      ref_raw_r_ = raw_right;
      win_start_ = now_s;
      win_dither_ = dither_active;
    }
    if (dither_active != win_dither_) {
      reset_window();
      return;
    }
    acc_l_ += std::abs(meas_left);
    acc_r_ += std::abs(meas_right);
    ++n_;

    if (now_s - win_start_ < cfg_.window_s || n_ == 0) {
      return;
    }
    const double mean_l = acc_l_ / n_;
    const double mean_r = acc_r_ / n_;
    if ((now_s - last_upd_) >= cfg_.hold_s) {
      update_one(est_l_, conf_l_, std::abs(ref_raw_l_), mean_l,
        win_dither_, stall_l_, fail_l_);
      update_one(est_r_, conf_r_, std::abs(ref_raw_r_), mean_r,
        win_dither_, stall_r_, fail_r_);
      last_upd_ = now_s;
      save();
    }
    reset_window();
  }

  Snapshot snapshot() const
  {
    std::lock_guard<std::mutex> lk(m_);
    Snapshot s;
    s.left_mmps = est_l_;
    s.right_mmps = est_r_;
    s.conf = std::min(conf_l_, conf_r_);   // 保守取小
    s.possible_stall = possible_stall_;
    return s;
  }

private:
  double clamp(double v) const
  {
    return std::max(cfg_.min_mmps, std::min(cfg_.max_mmps, v));
  }

  void reset_window()
  {
    has_ref_ = false;
    n_ = 0;
    acc_l_ = acc_r_ = 0.0;
  }

  void update_one(double & est, double & conf, double raw_abs, double mean_abs,
    bool dither, double & stall_s, int & fail_streak)
  {
    if (raw_abs < cfg_.floor_mmps) {
      return;
    }
    if (mean_abs < cfg_.stall_eps_mmps) {
      // 窗口内没动：累计堵转时间；连续多窗仍不动且确实在发抖振脉冲 →
      // 温和上调死区估计（可能是真实死区比配置大）。
      stall_s += cfg_.window_s;
      ++fail_streak;
      if (stall_s >= cfg_.stall_timeout_s) {
        possible_stall_ = true;
      }
      if (dither && fail_streak >= 3) {
        est = std::min(cfg_.max_mmps, est + cfg_.update_limit_mmps);
        conf = std::max(0.0, conf - 0.05);
        fail_streak = 0;
      }
      return;
    }
    // 轮子在动 → 这一档速度可执行，死区 ≤ 该档。
    stall_s = 0.0;
    fail_streak = 0;
    possible_stall_ = false;
    conf = std::min(1.0, conf + 0.1);
    // 非抖振且 raw 低于配置死区时，实际发出去的是被抬起后的死区值，
    // 不能据此把估计降到 raw 以下。
    const double upper =
      (dither || raw_abs >= cfg_.deadband_mmps) ? raw_abs : est;
    if (upper < est) {
      est = std::max(upper, est - cfg_.update_limit_mmps);
      est = clamp(est);
    }
  }

  void load()
  {
    if (cfg_.persist_file.empty()) {
      return;
    }
    std::ifstream f(cfg_.persist_file);
    if (!f) {
      return;
    }
    double l = 0.0, r = 0.0, c = 0.0;
    if (f >> l >> r >> c) {
      est_l_ = clamp(l);
      est_r_ = clamp(r);
      conf_l_ = std::max(0.0, std::min(1.0, c));
      conf_r_ = conf_l_;
    }
  }

  void save() const
  {
    if (cfg_.persist_file.empty()) {
      return;
    }
    try {
      const std::filesystem::path p(cfg_.persist_file);
      if (p.has_parent_path()) {
        std::filesystem::create_directories(p.parent_path());
      }
      const std::string tmp = cfg_.persist_file + ".tmp";
      {
        std::ofstream f(tmp, std::ios::trunc);
        if (!f) {
          return;
        }
        f << est_l_ << " " << est_r_ << " " << std::min(conf_l_, conf_r_) << "\n";
        f.flush();
        if (!f) {
          return;
        }
      }
      std::filesystem::rename(tmp, p);
    } catch (...) {
      // 落盘失败不影响运行
    }
  }

  Config cfg_;
  mutable std::mutex m_;
  double est_l_ = 110.0, est_r_ = 110.0;
  double conf_l_ = 0.0, conf_r_ = 0.0;
  double stall_l_ = 0.0, stall_r_ = 0.0;
  int fail_l_ = 0, fail_r_ = 0;
  bool possible_stall_ = false;

  bool has_ref_ = false;
  bool win_dither_ = false;
  int ref_raw_l_ = 0, ref_raw_r_ = 0;
  double win_start_ = 0.0;
  double acc_l_ = 0.0, acc_r_ = 0.0;
  int n_ = 0;
  double last_upd_ = -1e9;
};

}  // namespace cerberus_chassis_cpp
