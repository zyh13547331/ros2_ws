// 运动守卫。1:1 移植自 follow_person.py 的 _motion_guard / _min_clearance。
#include "cerberus_follow_cpp/motion_guard.hpp"

#include <algorithm>
#include <cmath>

namespace cerberus_follow_cpp
{
void MotionGuard::front_clearance(
  const ScanView & scan, double now, bool & has, double & value,
  bool & fresh) const
{
  fresh = scan.fresh(now, scan.stamp(), cfg_.scan_timeout);
  has = scan.nearest_in_window_filtered(
    0.0, cfg_.safety_arc, cfg_.max_scan_range, cfg_.safety_stop,
    cfg_.isolation, value);
}

bool MotionGuard::min_clearance(const ScanView & scan, double & out) const
{
  const double windows[] = {0.0, M_PI / 2.0, -M_PI / 2.0, M_PI};
  bool found = false;
  double best = 0.0;
  for (double a : windows) {
    double v = 0.0;
    if (scan.nearest_in_window_filtered(
        a, cfg_.safety_arc, cfg_.max_scan_range, cfg_.safety_stop,
        cfg_.isolation, v))
    {
      if (!found || v < best) {
        best = v;
        found = true;
      }
    }
  }
  if (!found) {
    return false;
  }
  out = best;
  return true;
}

void MotionGuard::reset_cache()
{
  obstacle_at_ = 0.0;
  obstacle_valid_ = false;
  obstacle_value_ = 0.0;
}

GuardResult MotionGuard::evaluate(
  const ScanView & scan, const DepthFrame & depth, const Intrinsics & intr,
  const BoxPx * target, double bearing, double now, bool fresh,
  bool depth_fresh)
{
  GuardResult g;

  // ---- 激光两个硬停窗口（已应用孤立点过滤）----
    // 过滤后：只有孤立近点时值会重算到 gate 之外，返回值仍代表「这个方向
    // 最近的可靠距离」，所以下面和安全距离的比较逻辑一个字都不用改。
  double forward = 0.0;
    const bool has_forward = scan.nearest_in_window_filtered(
      0.0, cfg_.safety_arc, cfg_.max_scan_range, cfg_.safety_stop,
      cfg_.isolation, forward);
  double turning = 0.0;
    const bool has_turning = scan.nearest_in_window_filtered(
      bearing, cfg_.safety_arc, cfg_.max_scan_range, cfg_.safety_stop,
      cfg_.isolation, turning);

  bool has_hard = false;
  double hard_min = 0.0;
  if (has_forward) {
    hard_min = forward;
    has_hard = true;
  }
  if (has_turning && (!has_hard || turning < hard_min)) {
    hard_min = turning;
    has_hard = true;
  }
  if (has_hard && hard_min < cfg_.safety_stop) {
    g.blocked = true;
    g.scale = 0.0;
    g.has_ref = true;
    g.ref = hard_min;
    return g;
  }

  // ---- 深度非地面障碍（带缓存）----
  // 【CT-8】深度流中断（depth_fresh=false）时跳过深度检测并清缓存：
  // 旧实现直接吃最后一帧 depth_，一次近障会让 SafeStop 永久卡住不恢复。
  bool has_near = false;
  double near = 0.0;
  if (cfg_.obstacle_check && depth_fresh) {
    if (now - obstacle_at_ >= cfg_.obstacle_interval || obstacle_at_ == 0.0) {
      obstacle_at_ = now;
      obstacle_valid_ = nearest_obstacle(
        depth, intr, target, cfg_.obstacle, obstacle_value_);
    }
    has_near = obstacle_valid_;
    near = obstacle_value_;
  } else if (!depth_fresh) {
    obstacle_at_ = 0.0;
    obstacle_valid_ = false;
  }
  if (has_near && near < cfg_.obstacle_stop) {
    g.blocked = true;
    g.scale = 0.0;
    g.has_ref = true;
    g.ref = near;
    return g;
  }

  // ---- 侧方余量按比例减速 ----
  double wide = 0.0;
    const bool has_wide = scan.nearest_in_window_filtered(
      0.0, cfg_.safety_arc * 2.4, cfg_.max_scan_range, cfg_.safety_stop,
      cfg_.isolation, wide);

  const bool has_ref = has_hard || has_wide;
  const double ref = has_hard ? hard_min : wide;
  double scale = 1.0;
  if (cfg_.slow_margin > 0.0 && has_ref) {
    const double margin = ref - cfg_.safety_stop;
    if (margin < cfg_.slow_margin) {
      scale = std::max(0.0, margin / cfg_.slow_margin);
    }
  }

  if (has_near && cfg_.obstacle_slow > cfg_.obstacle_stop &&
    near < cfg_.obstacle_slow)
  {
    const double span = cfg_.obstacle_slow - cfg_.obstacle_stop;
    const double k = std::max(0.0, (near - cfg_.obstacle_stop) / span);
    scale = std::min(scale, k);
  }

  g.scale = scale;
  g.blocked = false;
  g.has_ref = has_ref;
  g.ref = has_ref ? ref : 0.0;
  if (!g.has_ref && has_near) {
    g.has_ref = true;
    g.ref = near;
  }
  (void)fresh;  // 新鲜度由调用方在 _tick 里先判（超时直接停车）
  return g;
}

}  // namespace cerberus_follow_cpp