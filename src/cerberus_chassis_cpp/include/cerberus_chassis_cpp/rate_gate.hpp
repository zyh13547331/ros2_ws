// 降频发布用的节拍门。
// 基准按周期累加而不是记"本次触发时刻"：上行约 104Hz、周期 20ms，若记触发
// 时刻，第 3 帧（19.2ms）不够、第 4 帧（28.8ms）才发，实际只有 ~35Hz。
#pragma once

namespace cerberus_chassis_cpp
{

  struct RateGate
  {
    double period = 1.0;
    bool has_last = false;
    double last = 0.0;
  };

// 按 period 判断这一路该不该发，返回 true 时同时推进时间基准。
inline bool rate_due(RateGate & g, double now_s)
{
  if (g.has_last && now_s - g.last < g.period) {
    return false;
  }
  if (!g.has_last || now_s - g.last >= 2.0 * g.period) {
    g.last = now_s;      // 断流/卡顿后重新对齐，避免追帧连发
  } else {
    g.last = g.last + g.period;
  }
  g.has_last = true;
  return true;
}

}  // namespace cerberus_chassis_cpp
