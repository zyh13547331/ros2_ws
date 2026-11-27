// 跟随控制律。1:1 移植自 follow_person.py 的 _direct_follow 里的速度计算
// 和 _publish_shaped 的限幅部分。
#include "cerberus_follow_cpp/follow_control.hpp"

#include <algorithm>
#include <cmath>

#include "cerberus_follow_cpp/util.hpp"

namespace cerberus_follow_cpp
{
ControlCommand compute_direct(
  double dist, double bearing, double age, bool from_ground,
  double ramp, double scale, const ControlConfig & cfg)
{
  ControlCommand cmd;
  if (age > cfg.detection_timeout) {
    // lost_timeout(2s) 只用来判定状态字；控速必须在检测一断时就停，
    // 否则 0.15m/s 下会盲走 0.3m。
    cmd.stale = true;
    return cmd;
  }

  // 检测年龄进入 uncertain 区间：降速保持朝向；单目兜底测距再乘一次
  // 可信度系数（不覆盖深度结果，只降速）。
  cmd.uncertain = age > cfg.uncertain_timeout;
  if (cmd.uncertain) {
    scale *= cfg.uncertain_speed_scale;
  }
  if (from_ground) {
    scale *= cfg.ground_speed_scale;
  }

  // 速度随距离线性爬升：< speed_ramp_min 不动，到 speed_ramp_max
  // 时达到 max_linear，中间按比例；人走得慢时靠近就自动减速。
  double linear = cfg.max_linear * ramp * scale;

  double angular = 0.0;
  if (std::fabs(bearing) > cfg.angular_deadband) {
    angular = clamp(
      cfg.angular_gain * bearing, -cfg.max_angular, cfg.max_angular);
  }

  // 人偏得太多时先原地转向：边走边转会斜切到人身上。
  // 但硬切线速度会让车"走走停停"——偏 22° 就停平移，人稍微横走就跟不上。
  // 改成在 arc_slowdown_span 内衰减：偏得越多走得越慢，转得越多，
  // 但仍保留一部分前进分量，走弧线绕过去（和手动 W+D 一样）。
  if (std::fabs(bearing) > cfg.turn_in_place_angle) {
    if (cfg.arc_steering) {
      const double over = std::fabs(bearing) - cfg.turn_in_place_angle;
      const double span = cfg.arc_slowdown_span > 1e-3 ?
        cfg.arc_slowdown_span : 1e-3;
      const double k = clamp(1.0 - over / span, 0.0, 1.0);
      linear *= k;
    } else {
      linear = 0.0;
    }
  }

  cmd.linear = linear;
  cmd.angular = angular;
  return cmd;
}

double shaped_linear(
  double nav_linear, double dist, double ramp, double scale,
  const ControlConfig & cfg)
{
  (void)dist;
  const double cap = cfg.max_linear * ramp * scale;
  return std::min(nav_linear, cap);
}

}  // namespace cerberus_follow_cpp