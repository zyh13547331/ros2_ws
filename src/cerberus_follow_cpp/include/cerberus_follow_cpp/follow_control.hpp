// 跟随控制律：距离 + 方位 -> 期望线速度/角速度。
//
// 只算「想要多少速度」，不知道谁在发、也不做饱和与限幅（那是
// VelocityShaper 的事）。这样控制律可以单独调、单独测，
// 也不会因为改了发速度的方式而连带改动增益。
#pragma once

namespace cerberus_follow_cpp
{
struct ControlConfig
{
  double max_linear = 0.50;
  double max_angular = 0.80;
  double angular_gain = 1.5;
  double angular_deadband = 0.05;
  double turn_in_place_angle = 0.60;
  // 弧线（边走边转）：偏角超过 turn_in_place_angle 后不是硬切线速度，
  // 而是在 arc_slowdown_span 的角宽内把线速度线性衰减到 0。
  // 关掉（false）恢复旧行为：先原地转正再走，走走停停跟不上人。
  bool arc_steering = true;
  double arc_slowdown_span = 0.55;
  double uncertain_timeout = 0.25;
  double uncertain_speed_scale = 0.5;
  double ground_speed_scale = 0.7;
  double detection_timeout = 0.5;
};

struct ControlCommand
{
  bool stale = false;      // 检测超时，必须停车
  double linear = 0.0;
  double angular = 0.0;
  bool uncertain = false;  // 处于 uncertain 区间（降速保持朝向）
};

// 合成一次控速指令。
//
// ramp 是距离爬升比例（0~1），scale 是安全/来源综合系数。
// 单目地面测距的可信度低于深度，按 ground_speed_scale 再乘一次
// （不覆盖深度结果，只降速）。
ControlCommand compute_direct(
  double dist, double bearing, double age, bool from_ground,
  double ramp, double scale, const ControlConfig & cfg);

// Nav2 模式下把 Nav2 输出的速度按「人距我多远」限幅。
//
// Nav2 不知道目标离车多近，所以速度曲线上限在这里做：
// v = min(Nav2 想要的速度, max_linear × 距离比例 × scale)。
// 人静止在 0.8m 时，Nav2 即使想开 0.20m/s，也只会输出 0.09。
double shaped_linear(
  double nav_linear, double dist, double ramp, double scale,
  const ControlConfig & cfg);

}  // namespace cerberus_follow_cpp