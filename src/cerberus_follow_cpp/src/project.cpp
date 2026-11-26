// 检测框 -> (斜距, 方位, 相机系脚点)。
//
// 1:1 移植自 follow_person.py 的 _project / _depth_z。
#include "cerberus_follow_cpp/project.hpp"

#include <cmath>

namespace cerberus_follow_cpp
{
const char * to_string(RangeSource s)
{
  switch (s) {
    case RangeSource::Depth: return "depth";
    case RangeSource::Ground: return "ground";
    default: return "-";
  }
}

Measurement project(
  const Intrinsics & intr, const BoxPx & box,
  const DepthFrame & depth, const RangeConfig & cfg)
{
  Measurement m;
  if (!intr.valid()) {
    return m;
  }
  const double fx = intr.fx;
  const double fy = intr.fy;
  const double cx = intr.cx;
  const double cy = intr.cy;

  const double u = box.center_u();
  // 归一化坐标：x_n 向右为正，v_n 是「脚点比光轴低多少个焦距」。
  const double v_n = (box.y_max - cy) / fy;
  const double x_n = (u - cx) / fx;

  // 相机光学系 x 朝右：atan(x_n) 为正 = 目标在画面右侧。
  // 但 ROS 的 angular.z 正方向是逆时针（向左），雷达角也是「正 = 左」。
  // 这里统一成「正 = 左」，否则直接控速时转向会反：目标偏右反而左转，
  // 越转越偏，形成正反馈（表现为车一直往一侧画弧）。
  m.bearing = -std::atan(x_n) + cfg.bearing_offset;

  // ---- 主路：深度图 ----
  if (cfg.use_depth && !depth.empty()) {
    const DepthStats st = depth_z(
      depth, box, cfg.depth_roi_top, cfg.depth_percentile,
      cfg.depth_min, cfg.depth_max, cfg.depth_min_points, cfg.depth_units);
    if (st.ok) {
      // 斜距 = 沿光轴 Z × 该像素射线的斜度
      const double dist = st.z * std::hypot(x_n, 1.0);
      if (dist >= cfg.min_distance && dist <= cfg.max_distance) {
        m.ok = true;
        m.dist = dist;
        m.source = RangeSource::Depth;
        m.point[0] = x_n * st.z;
        m.point[1] = v_n * st.z;
        m.point[2] = st.z;
        return m;
      }
    }
  }

  // ---- 备路：单目 + 地面约束 ----
  // v_n <= 0 表示脚在光轴之上 = 地上的人不可能在那儿，多半是误检，
  // 或者人太远、脚已经落到画面下边界之外。
  if (v_n <= 1e-3) {
    return m;
  }
  const double z = cfg.camera_height / v_n;
  if (z > cfg.max_scan_range) {
    // 距离大到没有意义（人已在 8m 外），直接丢，别让后续数学溢出
    return m;
  }
  const double dist = z * std::hypot(x_n, 1.0) * cfg.distance_scale;
  if (dist < cfg.min_distance || dist > cfg.max_distance) {
    return m;
  }
  m.ok = true;
  m.dist = dist;
  m.source = RangeSource::Ground;
  m.point[0] = x_n * z;
  m.point[1] = v_n * z;
  m.point[2] = z;
  return m;
}

}  // namespace cerberus_follow_cpp