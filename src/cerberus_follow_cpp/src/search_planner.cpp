// 搜索策略。1:1 移植自 follow_person.py 的 _pick_search_direction /
// _search_rate / _search_rotate 里的决策部分。
#include "cerberus_follow_cpp/search_planner.hpp"

#include <algorithm>
#include <cmath>

#include "cerberus_follow_cpp/util.hpp"

namespace cerberus_follow_cpp
{
double SearchPlanner::pick_direction(
  double bearing_rate, bool has_last_bearing, double last_bearing) const
{
  if (!cfg_.follow_bearing) {
    return cfg_.direction;
  }
  // 角速度要足够显著才算数：检测框抖动引起的 ±0.3rad/s 不能当方向。
  // 门限取 0.25rad/s ≈ 14°/s，对应 1.2m 处约 0.3m/s 的侧移。
  if (std::fabs(bearing_rate) > 0.25) {
    return bearing_rate > 0.0 ? 1.0 : -1.0;
  }
  if (has_last_bearing && std::fabs(last_bearing) > 0.12) {
    return last_bearing > 0.0 ? 1.0 : -1.0;
  }
  return cfg_.direction;
}

double SearchPlanner::rate(double bearing_rate, double dir_used) const
{
  double r = cfg_.angular;
  if (cfg_.bearing_gain > 0.0) {
    r = std::max(r, std::fabs(bearing_rate) * cfg_.bearing_gain);
  }
  r = clamp(r, cfg_.angular, cfg_.max_angular);
  return r * dir_used;
}

double SearchPlanner::begin(
  double bearing_rate, bool has_last_bearing, double last_bearing)
{
  started_ = true;
  elapsed_ = 0.0;
  last_ = 0.0;
  dir_used_ = pick_direction(bearing_rate, has_last_bearing, last_bearing);
  return dir_used_;
}

void SearchPlanner::accrue(double now)
{
  if (!started_) {
    return;
  }
  if (last_ > 0.0) {
    // 单次最多记 0.5s：主循环卡住（比如系统 load 突然飙高）时不该
    // 一次就把预算吃掉，否则人刚走开就把 20s 用完、之后再也不转。
    elapsed_ += std::min(now - last_, 0.5);
  }
  last_ = now;
  if (started_at_ == 0.0) {
    started_at_ = now;
  }
}

bool SearchPlanner::should_restart(double now) const
{
  if (cfg_.restart_delay <= 0.0 || !started_) {
    return false;
  }
  return (now - started_at_) > (cfg_.duration + cfg_.restart_delay);
}

}  // namespace cerberus_follow_cpp