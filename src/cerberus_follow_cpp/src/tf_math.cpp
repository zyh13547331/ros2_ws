// 1:1 移植自 follow_person.py 的 _transform_point / _make_goal。
#include "cerberus_follow_cpp/tf_math.hpp"

#include <algorithm>
#include <cmath>

namespace cerberus_follow_cpp
{
Vec3 transform_point(const Vec3 & point, const Transform3 & tf)
{
  const double qx = tf.rotation.x;
  const double qy = tf.rotation.y;
  const double qz = tf.rotation.z;
  const double qw = tf.rotation.w;

  // q * v * q^-1，展开以省掉 tf2_geometry_msgs 依赖。
  const double tx = 2.0 * (qy * point.z - qz * point.y);
  const double ty = 2.0 * (qz * point.x - qx * point.z);
  const double tz = 2.0 * (qx * point.y - qy * point.x);

  Vec3 out;
  out.x = point.x + qw * tx + qy * tz - qz * ty;
  out.y = point.y + qw * ty + qz * tx - qx * tz;
  out.z = point.z + qw * tz + qx * ty - qy * tx;
  out.x += tf.translation.x;
  out.y += tf.translation.y;
  out.z += tf.translation.z;
  return out;
}

GoalPose make_goal(
  double robot_x, double robot_y,
  double target_x, double target_y,
  double follow_distance, double min_advance)
{
  GoalPose g;
  const double dx = target_x - robot_x;
  const double dy = target_y - robot_y;
  const double distance = std::hypot(dx, dy);
  g.distance = distance;
  if (distance <= follow_distance || distance <= 1e-6) {
    return g;
  }
  const double ux = dx / distance;
  const double uy = dy / distance;
  const double advance = std::min(
    std::max(distance - follow_distance, min_advance), distance);
  g.x = robot_x + advance * ux;
  g.y = robot_y + advance * uy;
  // 朝向目标（人）
  g.yaw = std::atan2(target_y - g.y, target_x - g.x);
  g.valid = true;
  return g;
}

}  // namespace cerberus_follow_cpp