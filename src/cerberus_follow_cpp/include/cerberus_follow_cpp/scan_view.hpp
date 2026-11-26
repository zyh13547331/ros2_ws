// 激光扫描的预计算视图 + 任意角度窗口最近距离。
//
// 对应 Python 的 _on_scan / _scan_min。原来的三角函数预算在 numpy 里做，
// 这里用一次 lambda 预计算 cos/sin 表，查询时退化成「点积 + 取最小值」，
// 不需要任何逐元素 atan2。
#pragma once

#include <cmath>
#include <vector>

namespace cerberus_follow_cpp
{
class ScanView
{
public:
  // 用一帧 LaserScan 的极坐标表填充。ranges 里的 NaN/inf 原样保留，
  // 由 nearest_in_window() 过滤 —— 读数的有效性判断集中在一处。
  void assign(
    const std::vector<float> & ranges,
    double angle_min, double angle_increment, double range_max);

  void clear();

  // 数据是否新鲜（stamp > 0 且 age <= timeout）。
  bool fresh(double now, double stamp, double timeout) const;

  bool empty() const {return cos_.empty();}
  double range_max() const {return range_max_;}
  double stamp() const {return stamp_ms_;}
  void set_stamp(double s) {stamp_ms_ = s;}

  // |angle - center| <= half 窗口内的最近有效距离；窗口内无有效点返回 false。
  //
  // |a-c| <= half 等价于 cos(a-c) >= cos(half)（half 在 [0, pi] 内），
  // 用点积即可，不需要逐元素 atan2，也自动处理 ±pi 接缝。
  bool nearest_in_window(
    double center, double half, double max_range, double & out) const;

  // 某条射线的方向余弦，供调用方做「按 bearing 查窗口」以外的计算。
  size_t size() const {return cos_.size();}

private:
  std::vector<float> ranges_;
  std::vector<float> cos_;
  std::vector<float> sin_;
  double range_max_ = 0.0;
  double stamp_ms_ = 0.0;
};

}  // namespace cerberus_follow_cpp