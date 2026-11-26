// 相机内参与深度图缓存。
//
// 只负责「有一帧深度图 + 一个检测框，算出沿光轴的 Z」。不碰目标选择、
// 不碰控制，也不发消息 —— 这样投影模块（project.hpp）和障碍检测
// （obstacle.hpp）都能复用它，而它自己不依赖任何 ROS 消息类型。
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace cerberus_follow_cpp
{
// 相机内参，单位像素。
struct Intrinsics
{
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;

  bool valid() const {return fx > 0.0 && fy > 0.0;}
  bool operator==(const Intrinsics & o) const
  {
    return fx == o.fx && fy == o.fy && cx == o.cx && cy == o.cy;
  }
  bool operator!=(const Intrinsics & o) const {return !(*this == o);}
};

// 一帧深度图。16UC1 存 uint16（原始毫米），32FC1 存 float（已是米）。
//
// 为什么不统一转 float：16UC1 整图 307200 个 float32 是 1.2MB，10Hz 下
// 每秒分配 12MB 纯属浪费，而真正要算的只有检测框里那几百个像素。
// 所以保留原始类型，换算推迟到 depth_z() 里只对 ROI 做。
class DepthFrame
{
public:
  enum class Encoding {None, U16, F32};

  // 用一块 ROS 消息的内存构造（不拷贝，调用方保证内存在使用期内有效）。
  // 返回 false 表示编码不支持或 step/尺寸不自洽，调用方应忽略这一帧。
  bool assign(
    Encoding enc, int width, int height, uint32_t step,
    const uint8_t * data, size_t size);

  bool empty() const {return enc_ == Encoding::None || w_ <= 0 || h_ <= 0;}
  int width() const {return w_;}
  int height() const {return h_;}
  Encoding encoding() const {return enc_;}

  // 取 (u, v) 处的深度（米）。越界或编码未知返回 NaN。
  // 16UC1 乘 unit_scale（默认 0.001，即毫米转米）。
  double at(int u, int v, double unit_scale) const;

private:
  Encoding enc_ = Encoding::None;
  int w_ = 0;
  int h_ = 0;
  const uint8_t * data_ = nullptr;
  size_t size_ = 0;
};

// 深度图 ROI 统计结果。
struct DepthStats
{
  bool ok = false;       // false = 这一帧不可用，调用方应退回单目
  double z = 0.0;        // 沿光轴距离（米）
  int used_points = 0;   // 参与统计的有效像素数，仅用于日志
};

// 检测框（像素）。
struct BoxPx
{
  double x_min = 0.0;
  double y_min = 0.0;
  double x_max = 0.0;
  double y_max = 0.0;
  double center_u() const {return 0.5 * (x_min + x_max);}
};

// 在框的下半部取近端分位数当距离。
//
// roi_top_ratio 从框顶往下算：0.45 表示只取框的下 55%（腿/躯干），
// 因为框上半部是头、肩膀以及头后面的墙或走廊尽头，那些东西比人远得多，
// 会把统计量整体拉大。
//
// percentile 用近端而不是中位数：人的背后总有物体，取 15% 分位相当于
// 「最近的那片表面」，比中位数更贴近真实的人体距离。
DepthStats depth_z(
  const DepthFrame & frame, const BoxPx & box,
  double roi_top_ratio, double percentile,
  double depth_min, double depth_max,
  int min_points, double unit_scale);
}  // namespace cerberus_follow_cpp