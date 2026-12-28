#ifndef CERBERUS_NAVIGATION__GOAL_CAPTURE_CRITIC_HPP_
#define CERBERUS_NAVIGATION__GOAL_CAPTURE_CRITIC_HPP_

#include <string>

#include "dwb_core/trajectory_critic.hpp"

namespace cerberus_navigation
{

/**
 * @class GoalCaptureCritic
 * @brief 到点捕获 critic：把“接近目标”拆成 减速 -> 纯旋转对准 -> 到点。
 *
 * 替换标准 RotateToGoal 的原因：
 *  - RotateToGoal 在 xy_goal_tolerance 内只给速度加一个较小惩罚，仍允许
 *    边转边走弧线；实测接近速度 0.35m/s 时冲进窗口后会被 GoalAlign/Path
 *    Dist 拉出窗口，在目标周围画圈。
 *  - 本 critic 在 capture_radius 内：
 *      1) 当前线速度大于 trans_stopped_velocity：强制优先减速（按候选
 *         速度平方/一次项重罚），不让其他 critic 把它拉去走弧线；
 *      2) 已在目标 xy 容差内且停稳：只允许纯旋转，按目标 yaw 误差打分，
 *         禁止任何线性速度；
 *      3) 停在 (goal_xy_tolerance, capture_radius] 之间：允许以 creep_speed
 *         慢爬靠近，防止窗口大于 goal_checker 容差时出现死区。
 */
class GoalCaptureCritic : public dwb_core::TrajectoryCritic
{
public:
  void onInit() override;

  bool prepare(
    const geometry_msgs::msg::Pose2D & pose,
    const nav_2d_msgs::msg::Twist2D & vel,
    const geometry_msgs::msg::Pose2D & goal,
    const nav_2d_msgs::msg::Path2D & global_plan) override;

  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & traj) override;

protected:
  double capture_radius_{0.40};
  double goal_xy_tolerance_{0.20};
  double trans_stopped_velocity_{0.05};
  double creep_speed_{0.10};
  double decel_weight_{2000.0};
  double decel_quad_weight_{1000.0};
  double rotate_weight_{100.0};
  double creep_weight_{500.0};
  double creep_fast_weight_{5000.0};

  double goal_x_{0.0}, goal_y_{0.0}, goal_yaw_{0.0};
  double dist_to_goal_{0.0};
  double current_speed_{0.0};
  bool in_capture_{false};
};

}  // namespace cerberus_navigation

#endif  // CERBERUS_NAVIGATION__GOAL_CAPTURE_CRITIC_HPP_
