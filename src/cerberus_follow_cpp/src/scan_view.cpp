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

namespace
{
// 点 (x, y) 是否落在车体矩形轮廓内（各边再放宽 slack，抵消贴边抖动）。
inline bool inside_body(
  double x, double y, double center_x, double half_length, double half_width,
  double slack)
{
  return std::fabs(x - center_x) <= half_length + slack &&
         std::fabs(y) <= half_width + slack;
}
}  // namespace

bool ScanView::nearest_in_window_filtered(
  double center, double half, double max_range, double gate,
  const IsolationFilter & filter, double & out,
  bool * isolated_only) const
{
  if (isolated_only != nullptr) {
    *isolated_only = false;
  }
  if (cos_.empty()) {
    return false;
  }
  if (!filter.enabled) {
    return nearest_in_window(center, half, max_range, out);
  }

  const double c_center = std::cos(center);
  const double s_center = std::sin(center);
  const double c_half = std::cos(half);
  const double limit = std::min(
    max_range,
    range_max_ > 0.0 ? range_max_ : max_range);

  const bool self_filter =
    filter.body_half_length > 0.0 && filter.body_half_width > 0.0;
  // 矩形外再放宽 1cm：贴边的真障碍读数不能因为抖动被吞掉。
  const double body_slack = 0.01;
  const double near_limit = gate + std::max(0.0, filter.near_margin);
  const bool count_beams = filter.min_beams > 1;

  int near_count = 0;
  double nearest_any = std::numeric_limits<double>::infinity();
  double nearest_beyond = std::numeric_limits<double>::infinity();
  for (size_t k = 0; k < cos_.size(); ++k) {
    const double cdelta =
      static_cast<double>(cos_[k]) * c_center +
      static_cast<double>(sin_[k]) * s_center;
    if (cdelta < c_half) {
      continue;
    }
    const double r = static_cast<double>(ranges_[k]);
    if (!std::isfinite(r) || r <= 0.0 || r > limit) {
      continue;
    }
    if (self_filter &&
      inside_body(
        r * static_cast<double>(cos_[k]), r * static_cast<double>(sin_[k]),
        -filter.lidar_x,
        filter.body_half_length, filter.body_half_width, body_slack))
    {
      // 车体内部：车载附件（排线、支架），不参与判障
      continue;
    }
    if (r < nearest_any) {
      nearest_any = r;
    }
    if (count_beams && r <= near_limit) {
      ++near_count;
    } else if (r < nearest_beyond) {
      nearest_beyond = r;
    }
  }

  if (!count_beams) {
    if (!std::isfinite(nearest_any)) {
      return false;
    }
    out = nearest_any;
    return true;
  }

  if (near_count >= filter.min_beams) {
    // 近点够多：这是真障碍，按最保守的值报。
    if (!std::isfinite(nearest_any)) {
      return false;
    }
    out = nearest_any;
    return true;
  }

  if (near_count > 0) {
    if (isolated_only != nullptr) {
      *isolated_only = true;
    }
    // 只有孤立近点：丢掉它们，用 near_limit 之外最近的那个点。
    if (!std::isfinite(nearest_beyond)) {
      return false;                 // 其余方向是空的
    }
    out = nearest_beyond;
    return true;
  }

  if (!std::isfinite(nearest_any)) {
    return false;
  }
  out = nearest_any;
  return true;
}

}  // namespace cerberus_follow_cpp