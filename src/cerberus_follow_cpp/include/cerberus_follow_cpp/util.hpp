// 跟随节点共用的小工具。放在单独文件里，避免每个模块各自重复定义。
#pragma once

#include <algorithm>
#include <cmath>

namespace cerberus_follow_cpp
{
// 把 v 夹到 [lo, hi]。
inline double clamp(double v, double lo, double hi)
{
  return std::max(lo, std::min(hi, v));
}
}  // namespace cerberus_follow_cpp