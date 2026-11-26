// 源表与限幅。1:1 移植自 mode_manager.py 的 _clamp / _is_moving / sources 段。
#include "cerberus_task_cpp/source_table.hpp"

#include <algorithm>
#include <cmath>

namespace cerberus_task_cpp
{
namespace
{
double clamp(double v, double lo, double hi)
{
  return std::max(lo, std::min(hi, v));
}
}  // namespace

Twist clamp_twist(const Twist & src, const ClampLimits & lim)
{
  Twist out;   // 默认全 0
  out.linear.x = clamp(
    src.linear.x, -lim.max_linear_reverse, lim.max_linear);
  out.linear.y = 0.0;    // 差速底盘没有横移，直接清零
  out.linear.z = 0.0;
  out.angular.x = 0.0;
  out.angular.y = 0.0;
  out.angular.z = clamp(src.angular.z, -lim.max_angular, lim.max_angular);
  return out;
}

bool is_moving(const Twist & tw, double eps)
{
  return std::fabs(tw.linear.x) > eps || std::fabs(tw.linear.y) > eps ||
         std::fabs(tw.angular.z) > eps;
}

SourceTable::SourceTable()
: SourceTable("cmd_vel", "cmd_vel", "cmd_vel_teleop")
{
}

SourceTable::SourceTable(
  const std::string & follow, const std::string & waypoint,
  const std::string & teleop)
{
  // idle / estop 不进表：它们不产生速度，topic_for() 返回空串。
  by_mode_[kFollow] = follow;
  by_mode_[kWaypoint] = waypoint;
  by_mode_[kTeleop] = teleop;

  for (const auto & kv : by_mode_) {
    if (std::find(unique_.begin(), unique_.end(), kv.second) == unique_.end()) {
      unique_.push_back(kv.second);
    }
  }
  // sorted(set(...)) 在 Python 版里是排序的；保持一致让订阅创建顺序稳定，
  // 日志里也更好对照。
  std::sort(unique_.begin(), unique_.end());
}

std::string SourceTable::topic_for(const std::string & mode) const
{
  const auto it = by_mode_.find(mode);
  return it == by_mode_.end() ? std::string() : it->second;
}

std::string SourceTable::label(const std::string & topic)
{
  if (topic == "cmd_vel") {
    return "nav2";
  }
  if (topic == "cmd_vel_nav") {
    return "nav2-raw";
  }
  if (topic == "cmd_vel_teleop") {
    return "teleop";
  }
  return topic;
}

}  // namespace cerberus_task_cpp