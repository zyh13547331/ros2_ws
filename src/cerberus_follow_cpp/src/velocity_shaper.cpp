// 速度整形。1:1 移植自 follow_person.py 的 _desaturate / _ramp_ratio / _slew。
#include "cerberus_follow_cpp/velocity_shaper.hpp"

#include <cmath>

#include "cerberus_follow_cpp/util.hpp"

namespace cerberus_follow_cpp
{
void VelocityShaper::desaturate(double & linear, double & angular) const
{
  const double half_track = cfg_.track_mm / 2000.0;      // m，轮距一半
  const double limit = cfg_.wheel_limit_mmps / 1000.0;   // m/s
  const double need = std::fabs(linear) + std::fabs(angular) * half_track;
  if (need <= limit || need <= 0.0) {
    return;
  }
  const double k = limit / need;
  linear *= k;
  angular *= k;
}

double VelocityShaper::ramp_ratio(double dist) const
{
  const double span = cfg_.speed_ramp_max - cfg_.speed_ramp_min;
  if (span <= 0.0) {
    return dist > cfg_.speed_ramp_min ? 1.0 : 0.0;
  }
  const double t = clamp((dist - cfg_.speed_ramp_min) / span, 0.0, 1.0);
  // 线性时近端尾太长：区间中点就给了 50% 速度，人走近时车还在冲。
  // 指数 >1 把曲线压向远端，近距离先收速；1.0 保持原行为。
  const double e = cfg_.speed_ramp_exp;
  return (e > 1.0 && e < 8.0) ? std::pow(t, e) : t;
}

void VelocityShaper::slew(double & linear, double & angular, double now)
{
  double dt = now - last_at_;
  if (dt <= 0.0 || dt > 0.5) {
    // 第一帧或长时间没调用（模式刚切回来）：按控制周期算，不要用
    // 「几秒的间隔」去放大允许的加速度增量。
    dt = 1.0 / std::max(cfg_.control_rate, 1.0);
  }
  const double dv_up = cfg_.max_accel * dt;
  const double dv_down = cfg_.max_decel * dt;
  const double dw = cfg_.max_angular_accel * dt;

  const double out_v = clamp(linear, last_v_ - dv_down, last_v_ + dv_up);
  const double out_w = clamp(angular, last_w_ - dw, last_w_ + dw);
  last_v_ = out_v;
  last_w_ = out_w;
  last_at_ = now;
  linear = out_v;
  angular = out_w;
}

void VelocityShaper::reset_velocity()
{
  last_v_ = 0.0;
  last_w_ = 0.0;
}

}  // namespace cerberus_follow_cpp