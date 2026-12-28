#include "cerberus_navigation/goal_capture_critic.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "pluginlib/class_list_macros.hpp"

namespace cerberus_navigation
{

namespace
{
double angle_diff(double a, double b)
{
  return std::atan2(std::sin(a - b), std::cos(a - b));
}
}  // namespace

void GoalCaptureCritic::onInit()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("GoalCaptureCritic: parent lifecycle node expired");
  }

  auto declare = [&](const std::string & suffix, double def) {
    const std::string param = dwb_plugin_name_ + "." + name_ + "." + suffix;
    if (!node->has_parameter(param)) {
      node->declare_parameter(param, rclcpp::ParameterValue(def));
    }
    double value = def;
    node->get_parameter(param, value);
    return value;
  };

  capture_radius_ = declare("capture_radius", 0.40);
  goal_xy_tolerance_ = declare("goal_xy_tolerance", 0.20);
  trans_stopped_velocity_ = declare("trans_stopped_velocity", 0.05);
  creep_speed_ = declare("creep_speed", 0.10);
  decel_weight_ = declare("decel_weight", 2000.0);
  decel_quad_weight_ = declare("decel_quad_weight", 1000.0);
  rotate_weight_ = declare("rotate_weight", 100.0);
  creep_weight_ = declare("creep_weight", 500.0);
  creep_fast_weight_ = declare("creep_fast_weight", 5000.0);

  if (capture_radius_ < goal_xy_tolerance_) {
    capture_radius_ = goal_xy_tolerance_;
  }
}

bool GoalCaptureCritic::prepare(
  const geometry_msgs::msg::Pose2D & pose,
  const nav_2d_msgs::msg::Twist2D & vel,
  const geometry_msgs::msg::Pose2D & goal,
  const nav_2d_msgs::msg::Path2D & /*global_plan*/)
{
  goal_x_ = goal.x;
  goal_y_ = goal.y;
  goal_yaw_ = goal.theta;
  dist_to_goal_ = std::hypot(goal_x_ - pose.x, goal_y_ - pose.y);
  current_speed_ = std::hypot(vel.x, vel.y);
  in_capture_ = dist_to_goal_ <= capture_radius_;
  return true;
}

double GoalCaptureCritic::scoreTrajectory(const dwb_msgs::msg::Trajectory2D & traj)
{
  if (!in_capture_ || traj.poses.empty()) {
    return 0.0;
  }

  const double cand_speed = std::hypot(traj.velocity.x, traj.velocity.y);
  const auto & end = traj.poses.back();
  const double end_dist = std::hypot(end.x - goal_x_, end.y - goal_y_);
  const double yaw_err = std::fabs(angle_diff(goal_yaw_, end.theta));

  // 阶段 1：还没停稳，强制优先减速，避免其他 critic 把车拉成弧线。
  if (current_speed_ > trans_stopped_velocity_) {
    return decel_weight_ * cand_speed +
           decel_quad_weight_ * cand_speed * cand_speed +
           rotate_weight_ * yaw_err;
  }

  // 阶段 2：已进入 goal_checker 的 xy 容差，只允许原地旋转对准 yaw。
  if (dist_to_goal_ <= goal_xy_tolerance_) {
    if (cand_speed > trans_stopped_velocity_) {
      return 1.0e6 * cand_speed;
    }
    return rotate_weight_ * yaw_err;
  }

  // 阶段 3：停在容差外但仍在捕获半径内，允许慢爬靠近，禁止再加速。
  double score = creep_weight_ * end_dist;
  if (cand_speed > creep_speed_) {
    const double over = cand_speed - creep_speed_;
    score += creep_fast_weight_ * over * over;
  } else {
    score += 50.0 * cand_speed;
  }
  return score;
}

}  // namespace cerberus_navigation

PLUGINLIB_EXPORT_CLASS(cerberus_navigation::GoalCaptureCritic, dwb_core::TrajectoryCritic)
