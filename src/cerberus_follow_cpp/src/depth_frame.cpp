// 深度图的轻量视图 + ROI 分位数统计。
//
// 对应的 Python 原来是 numpy：np.frombuffer 零拷贝视图 + 布尔掩码 +
// np.percentile。这里手动做同样的事，好处是彻底去掉 numpy 依赖，
// 也顺手避免了「整图 astype(np.float32)」这种 1.2MB 的临时分配。
#include "cerberus_follow_cpp/depth_frame.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace cerberus_follow_cpp
{
namespace
{
// 第 p 百分位（线性插值，与 numpy 默认的 'linear' 方法一致）。
//
// 必须与 numpy 结果对齐：Python 版现场是按 numpy 的分位数值调参的，
// 换成最近秩法会让距离读数整体偏移一两厘米，跟现有 yaml 标定对不上。
double percentile(std::vector<double> & values, double p)
{
  const size_t n = values.size();
  if (n == 0) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  std::sort(values.begin(), values.end());
  if (n == 1) {
    return values[0];
  }
  const double pct = std::max(0.0, std::min(100.0, p));
  const double rank = pct / 100.0 * static_cast<double>(n - 1);
  const size_t lo = static_cast<size_t>(std::floor(rank));
  const size_t hi = std::min(lo + 1, n - 1);
  const double frac = rank - static_cast<double>(lo);
  return values[lo] + frac * (values[hi] - values[lo]);
}
}  // namespace

bool DepthFrame::assign(
  Encoding enc, int width, int height, uint32_t step,
  const uint8_t * data, size_t size)
{
  enc_ = Encoding::None;
  w_ = 0;
  h_ = 0;
  data_ = nullptr;
  size_ = 0;
  if (enc != Encoding::U16 && enc != Encoding::F32) {
    return false;
  }
  if (width <= 0 || height <= 0 || data == nullptr) {
    return false;
  }
  const size_t itemsize = (enc == Encoding::U16) ? 2u : 4u;
  // 行字节数必须精确等于 w*itemsize。带 padding 的布局会让按行下标
  // 计算的整体错位，算出来的距离是错的却不报错 —— 宁可不工作。
  if (step != static_cast<uint32_t>(width) * itemsize) {
    return false;
  }
  const size_t need = static_cast<size_t>(step) * static_cast<size_t>(height);
  if (size < need) {
    return false;
  }
  enc_ = enc;
  w_ = width;
  h_ = height;
  data_ = data;
  size_ = size;
  return true;
}

double DepthFrame::at(int u, int v, double unit_scale) const
{
  if (empty() || u < 0 || v < 0 || u >= w_ || v >= h_) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  if (enc_ == Encoding::F32) {
    const auto * p = reinterpret_cast<const float *>(data_) +
      static_cast<size_t>(v) * static_cast<size_t>(w_) + static_cast<size_t>(u);
    return static_cast<double>(*p);
  }
  const auto * p = reinterpret_cast<const uint16_t *>(data_) +
    static_cast<size_t>(v) * static_cast<size_t>(w_) + static_cast<size_t>(u);
  return static_cast<double>(*p) * unit_scale;
}

DepthStats depth_z(
  const DepthFrame & frame, const BoxPx & box,
  double roi_top_ratio, double percentile_v,
  double depth_min, double depth_max,
  int min_points, double unit_scale)
{
  DepthStats out;
  if (frame.empty()) {
    return out;
  }
  const int w = frame.width();
  const int h = frame.height();

  // ROI 边界：列用框的左右，行从「框顶往下 roi_top_ratio」到框底。
  const double v_top = box.y_min + roi_top_ratio * (box.y_max - box.y_min);
  int u0 = static_cast<int>(std::lround(box.x_min));
  int u1 = static_cast<int>(std::lround(box.x_max));
  int v0 = static_cast<int>(std::lround(v_top));
  int v1 = static_cast<int>(std::lround(box.y_max));
  u0 = std::max(0, std::min(w - 1, u0));
  u1 = std::max(0, std::min(w - 1, u1));
  v0 = std::max(0, std::min(h - 1, v0));
  v1 = std::max(0, std::min(h - 1, v1));
  if (u1 <= u0 || v1 <= v0) {
    return out;
  }

  // 隔行隔列抽样（步长固定 2）。ROI 可能几千个点，跟随 10Hz 没必要全算；
  // 抽样对分位数几乎没影响，但循环次数直接减到四分之一。
  std::vector<double> valid;
  valid.reserve(static_cast<size_t>((v1 - v0) / 2 + 1) * ((u1 - u0) / 2 + 1));
  for (int v = v0; v <= v1; v += 2) {
    for (int u = u0; u <= u1; u += 2) {
      const double d = frame.at(u, v, unit_scale);
      if (std::isfinite(d) && d >= depth_min && d <= depth_max) {
        valid.push_back(d);
      }
    }
  }
  out.used_points = static_cast<int>(valid.size());
  if (out.used_points < min_points) {
    // 人腿细、深色裤子反光弱，有效点可能很少。宁可退回单目，
    // 也不能拿噪音当距离。
    return out;
  }
  out.z = percentile(valid, percentile_v);
  out.ok = std::isfinite(out.z);
  return out;
}

}  // namespace cerberus_follow_cpp