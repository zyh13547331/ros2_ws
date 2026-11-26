// 检测框 -> 斜距 + 方位角。跟随的"测量"全在这里。
//
// 两条路都实现，因为它们覆盖区间互补：
//   深度  0.6~4m 准（Astra Pro Plus 物理极限），0.6m 内丢点
//   单目  0.35~2.5m 准（靠脚点），3m 外误差爆炸
// 人走紧跟到半米、走远到三米，两种场景都不会同时掉链子。
#pragma once

#include <string>

#include "cerberus_follow_cpp/depth_frame.hpp"

namespace cerberus_follow_cpp
{
// 测距来源。
enum class RangeSource
{
  None,
  Depth,   // 主路：深度图 ROI 近端分位
  Ground,  // 备路：单目 + 地面约束
};

const char * to_string(RangeSource s);

// 一次测量的完整结果。
struct Measurement
{
  bool ok = false;
  double dist = 0.0;      // 斜距（米）——到人身上的直线距离
  double bearing = 0.0;   // 方位（弧度，正 = 左），已加 bearing_offset
  RangeSource source = RangeSource::None;
  double point[3] = {0.0, 0.0, 0.0};  // 相机光学系下的目标点（米）
  // 相机光学系下的目标点，仅 use_nav2 需要；局部跟随用不到。
  // 存下来是为了避免重复三角化。
};

// 测距所需的标定/阈值参数。抽出来是为了让本模块不依赖 ROS 参数结构体。
struct RangeConfig
{
  double camera_height = 0.135;
  double distance_scale = 1.0;
  double bearing_offset = 0.0;
  double min_distance = 0.35;
  double max_distance = 4.0;
  double depth_roi_top = 0.45;
  double depth_percentile = 15.0;
  double depth_min = 0.60;
  double depth_max = 6.0;
  int depth_min_points = 12;
  double depth_units = 0.001;
  bool use_depth = true;
  double max_scan_range = 8.0;
};

// 把检测框投影成距离 + 方位。
//
// depth 可以是空帧（相机没起、深度关掉、帧过期），此时自动走单目。
// 深度值超出 [min_distance, max_distance] 也退回单目 —— 那种情况多半是
// 框里掺了背景。
Measurement project(
  const Intrinsics & intr, const BoxPx & box,
  const DepthFrame & depth, const RangeConfig & cfg);

}  // namespace cerberus_follow_cpp