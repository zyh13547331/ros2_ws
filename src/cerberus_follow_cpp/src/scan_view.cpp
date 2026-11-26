// 激光窗口查询。1:1 移植自 follow_person.py 的 _on_scan / _scan_min。
//
// 原注释保留：为什么不逐元素 atan2 —— _scan_min 在 20Hz × 3 个窗口里
// 反复查，每帧重算一次三角函数比每次都做 atan2 便宜一个数量级。
#include "cerberus_follow_cpp/scan_view.hpp"

#include <algorithm>
#include <limits>

namespace cerberus_follow_cpp
{
void ScanView::assign(
  const std::vector<float> & ranges,
  double angle_min, double angle_increment, double range_max)
{
  clear();
  if (angle_increment <= 0.0 || ranges.empty()) {
    return;
  }
  const size_t n = ranges.size();
  ranges_ = ranges;
  cos_.resize(n);
  sin_.resize(n);
  // 角度用 double 累加：float 在 ±3.14、步长 0.0087 时累加到第 700 个点
  // 已有可见误差，窗口边界会漂。
  for (size_t k = 0; k < n; ++k) {
    const double a = angle_min + angle_increment * static_cast<double>(k);
    cos_[k] = static_cast<float>(std::cos(a));
    sin_[k] = static_cast<float>(std::sin(a));
  }
  range_max_ = range_max;
}

void ScanView::clear()
{
  ranges_.clear();
  cos_.clear();
  sin_.clear();
  range_max_ = 0.0;
  stamp_ms_ = 0.0;
}

bool ScanView::fresh(double now, double stamp, double timeout) const
{
  return stamp > 0.0 && (now - stamp) <= timeout;
}

bool ScanView::nearest_in_window(
  double center, double half, double max_range, double & out) const
{
  if (cos_.empty()) {
    return false;
  }
  const double c_center = std::cos(center);
  const double s_center = std::sin(center);
  const double c_half = std::cos(half);

  const double limit = std::min(
    max_range,
    range_max_ > 0.0 ? range_max_ : max_range);

  bool found = false;
  double best = std::numeric_limits<double>::infinity();
  for (size_t k = 0; k < cos_.size(); ++k) {
    const double cdelta =
      static_cast<double>(cos_[k]) * c_center +
      static_cast<double>(sin_[k]) * s_center;
    if (cdelta < c_half) {
      continue;
    }
    const double r = static_cast<double>(ranges_[k]);
    // inf / 0 / 超量程都是「这里没东西」，不能当成障碍
    if (!std::isfinite(r) || r <= 0.0 || r > limit) {
      continue;
    }
    if (r < best) {
      best = r;
      found = true;
    }
  }
  if (!found) {
    return false;
  }
  out = best;
  return true;
}

}  // namespace cerberus_follow_cpp