// 纯数学的 TF 工具：四元数旋转点、生成跟随目标点。
//
// 为什么不依赖 tf2_geometry_msgs：只需要「四元数转一个点」和
// 「算一个保持距离的目标位姿」，引一个包只为几十行数学不划算。
#pragma once

namespace cerberus_follow_cpp
{
struct Vec3
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct Quat
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double w = 1.0;
};

struct Transform3
{
  Quat rotation;
  Vec3 translation;
};

// 用 transform 把相机系点变换到目标系（q * v * q^-1 + t）。
Vec3 transform_point(const Vec3 & point, const Transform3 & tf);

// 生成一个「在机器人前方、与目标保持 follow_distance」的位姿。
struct GoalPose
{
  bool valid = false;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double distance = 0.0;   // 机器人与目标的当前距离
};

// 超过期望跟随距离就该往前压，不再额外叠加死区：
// 旧逻辑要 1.0+0.15=1.15m 才发目标，表现就是「看到人却不动」。
//
// Nav2 的 goal checker 容差是 0.15~0.25m。若目标仅比车头前移 0.1m，
// 控制器会立刻判「已到达」而不输出任何速度（旧逻辑 1.15~1.3m 区间的
// 第二个不动原因）。所以强制最小前移量 min_advance，且不越过人。
GoalPose make_goal(
  double robot_x, double robot_y,
  double target_x, double target_y,
  double follow_distance, double min_advance);

}  // namespace cerberus_follow_cpp