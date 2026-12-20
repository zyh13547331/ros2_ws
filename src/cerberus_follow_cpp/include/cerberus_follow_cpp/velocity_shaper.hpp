// 速度整形：轮速饱和补偿 + 加速度限幅 + 距离爬升曲线。
//
// 三件事都是「把想要的速度变成能给的速度」，放在一处才好解释为什么
// 车实际走的速度可能不等于指令值。
#pragma once

namespace cerberus_follow_cpp
{
struct ShapeConfig
{
  double track_mm = 324.0;
  double wheel_limit_mmps = 500.0;
  double max_accel = 0.5;
  double max_decel = 1.0;
  double max_angular_accel = 3.0;
  double control_rate = 20.0;
  double speed_ramp_min = 0.50;
  double speed_ramp_max = 1.00;
  // 爬升曲线的形状指数。1.0 = 线性（旧行为）；>1 让近端更"软"：
  // 同样在 [min,max] 区间里，速度在远侧涨得快、近侧压得更低。
  // 2.0 时 0.75m（区间中点）只输出 25% 而不是 43%，
  // 车靠近人时会明显先收速，不会冲到脚边才丢目标。
  double speed_ramp_exp = 1.0;
};

class VelocityShaper
{
public:
  void configure(const ShapeConfig & cfg) {cfg_ = cfg;}
  const ShapeConfig & config() const {return cfg_;}

  // 边前进边转向时按轮速上限等比收缩，保住转向能力。
  //
  // 底盘的差速解算是 vl = v - w*track/2, vr = v + w*track/2，
  // 然后【每一侧各自】夹到 ±CHASSIS_MAX_WHEEL_MMPS。固件是分侧独立限幅的，
  // 所以某一侧先饱和时另一侧照走 —— 结果是实际角速度低于指令值，
  // 而调用方完全不知情。旧车实测（track=211mm, 上限 500mm/s）；car_v3 track=324mm：
  //   指令 v=0.50 w=0.90 -> 轮速 405/595 -> 实际 w 被削
  //   指令 v=0.50 w=0.50 -> 轮速 447/553 -> 实际 w 被削
  // 0.50m/s 正是 follow 的 max_linear，也就是说只要车在满速前进，
  // 转向指令就会被悄悄吃掉。越限时按同一比例 k 同时缩小 v 和 w，
  // 让旁边轮刚好顶到上限：角速度按设计值生效，代价只是线速度略降。
  void desaturate(double & linear, double & angular) const;

  // 距离 -> 速度比例（0~1）。两种跟模式共用同一条曲线。
  double ramp_ratio(double dist) const;

  // 按加速度上限把这一帧的速度从上一帧平滑过去。
  void slew(double & linear, double & angular, double now);

  // 上一个实际输出的速度（用于日志与 slew）。
  double last_linear() const {return last_v_;}
  double last_angular() const {return last_w_;}

  // 零速不走斜率限制：安全优先，立即归零。
  void reset_velocity();

private:
  ShapeConfig cfg_;
  double last_v_ = 0.0;
  double last_w_ = 0.0;
  double last_at_ = 0.0;
};

}  // namespace cerberus_follow_cpp