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
// 激光回波过滤。
//
// 两道独立的口径，解决两个不同的坑：
//
// 1) `body_half_length / body_half_width` —— 车体自身的规避。
//    激光在 base 系有 x 偏置（car_v3 lidar x=+50mm，由 lidar_x 传入），
//    读数落在车体轮廓内部时物理上不可能是外部障碍，只能是车身附件。
//    按矩形轮廓逐 beam 求交（不是用一个半径）才对：正前方车体伸到 0.200m，
//    侧向只有 0.105m，用单一半径会把侧向的真障碍误删。
//
// 2) `min_beams` —— 反光、水雾、单点误码会零星打出假近点。窗口内落在
//    (车体轮廓, safety_stop + near_margin] 的点数少于 min_beams 时降级为
//    警告，不触发硬停。
struct IsolationFilter
{
  bool enabled = true;
  int min_beams = 3;          // 窗口内近点数达到这个值才算真障碍
  double near_margin = 0.10;  // 「近点」的判定放宽量：r < safety_stop + margin
  // 车体轮廓（半长 / 半宽，米）。<= 0 关闭车体过滤。默认值取自 URDF：
  // body_length 0.400 / 2 = 0.200，body_width 0.210 / 2 = 0.105。
  double body_half_length = 0.200;
  double body_half_width = 0.105;
  // 雷达在 base 系的 x 偏移（car_v3 为 +0.050m）。激光点 x 是相对雷达的，
  // 过滤车体矩形时必须把它换回 base 系，否则前后各错 5cm。
  double lidar_x = 0.050;
};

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

  // 带孤立点过滤的版本。
  //
  // 窗口内落在 (0, gate] 的点数 < filter.min_beams 时，把这些点当作孤立
  // 异常丢弃，再在窗口内重新求最近距离：
  //   * 剩下的点都 >= gate  -> 返回 gate 之外的最小值（正常环境里的墙）
  //   * 剩下的点全都更远/没有 -> 返回 false（前方空）
  // 这样「一个点在 0.12m」不再把车锁死，而「真的贴近障碍」因为点数多
  // 依然会被判为 blocked。
  bool nearest_in_window_filtered(
    double center, double half, double max_range, double gate,
    const IsolationFilter & filter, double & out,
    bool * isolated_only = nullptr) const;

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