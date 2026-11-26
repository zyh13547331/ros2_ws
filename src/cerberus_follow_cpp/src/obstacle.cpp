// 非地面障碍检测。1:1 移植自 follow_person.py 的 _nearest_obstacle。
#include "cerberus_follow_cpp/obstacle.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace cerberus_follow_cpp
{
bool nearest_obstacle(
  const DepthFrame & depth, const Intrinsics & intr,
  const BoxPx * target, const ObstacleConfig & cfg, double & out)
{
  if (depth.empty() || !intr.valid()) {
    return false;
  }
  const int h = depth.height();
  const int w = depth.width();
  const int stride = std::max(1, cfg.stride);

  // 只从光心那一行往下看：光心以上是天空/天花板，不可能有地面。
  const int v0 = static_cast<int>(
    std::min(static_cast<double>(h - 1), std::max(intr.cy, 0.0)));
  if (v0 >= h - 1) {
    return false;
  }

  // 目标框左右边界（含余量），用来剔除「跟随对象自己的腿」。
  double left = 0.0;
  double right = 0.0;
  if (target != nullptr) {
    left = std::min(target->x_min, target->x_max) - cfg.box_margin_px;
    right = std::max(target->x_min, target->x_max) + cfg.box_margin_px;
  }

  bool any_col = false;
  double best = std::numeric_limits<double>::infinity();
  int hits = 0;

  for (int v = v0; v < h; v += stride) {
    // 该行对应的俯角。地面理论距离 = camera_height / sin(theta)。
    const double theta = std::atan2(
      static_cast<double>(v) - intr.cy, intr.fy);
    const double sin_t = std::sin(theta);
    const double floor_dist = (sin_t > 1e-3)
      ? cfg.camera_height / sin_t
      : std::numeric_limits<double>::infinity();

    for (int u = 0; u < w; u += stride) {
      if (target != nullptr) {
        // keep = (u < left) | (u > right)
        if (!(static_cast<double>(u) < left || static_cast<double>(u) > right)) {
          continue;
        }
      }
      any_col = true;
      const double d = depth.at(u, v, cfg.depth_units);
      if (!std::isfinite(d)) {
        continue;
      }
      if (d < cfg.depth_min || d > cfg.depth_max) {
        continue;
      }
      // 两个条件都要满足：比例判据过滤远处的整体偏差，
      // 余量判据压掉近处（地面距离 0.6~0.9m 那几行）的深度噪声误报。
      if (!(d < floor_dist * cfg.ground_ratio)) {
        continue;
      }
      if (!(d < floor_dist - cfg.margin)) {
        continue;
      }
      ++hits;
      if (d < best) {
        best = d;
      }
    }
  }

  if (!any_col || hits < cfg.min_points) {
    return false;
  }
  if (!std::isfinite(best)) {
    return false;
  }
  out = best;
  return true;
}

}  // namespace cerberus_follow_cpp