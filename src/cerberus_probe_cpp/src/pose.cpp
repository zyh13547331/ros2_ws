#include "cerberus_probe_cpp/pose.hpp"

#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"

namespace cerberus_probe_cpp
{

std::optional<std::array<double, 7>> tf_latest(
  const std::shared_ptr<tf2_ros::Buffer> & buffer,
  const std::string & from, const std::string & to)
{
  if (!buffer) {
    return std::nullopt;
  }
  try {
    // 零超时 = 取 latest，绝不外推
    const auto tfm = buffer->lookupTransform(from, to, tf2::TimePointZero);
    const auto & t = tfm.transform.translation;
    const auto & q = tfm.transform.rotation;
    return std::array<double, 7>{t.x, t.y, t.z, q.x, q.y, q.z, q.w};
  } catch (const std::exception &) {
    return std::nullopt;      // 缺该变换是常态
  }
}

Pose2D to_xyaw(const std::array<double, 7> & t)
{
  const double qy = t[4], qz = t[5], qw = t[6];
  return Pose2D{t[0], t[1],
    std::atan2(2.0 * (qw * qz + t[3] * qy), 1.0 - 2.0 * (qy * qy + qz * qz))};
}

Pose2D compose(const std::array<double, 7> & t1, const std::array<double, 7> & t2)
{
  const double x1 = t1[0], y1 = t1[1];
  const double ax = t1[3], ay = t1[4], az = t1[5], aw = t1[6];
  const double x2 = t2[0], y2 = t2[1], z2 = t2[2];
  const double bx = t2[3], by = t2[4], bz = t2[5], bw = t2[6];
  // q = qa ⊗ qb
  const double qw = aw * bw - ax * bx - ay * by - az * bz;
  const double qx = aw * bx + ax * bw + ay * bz - az * by;
  const double qy = aw * by - ax * bz + ay * bw + az * bx;
  const double qz = aw * bz + ax * by - ay * bx + az * bw;
  // p = pa + R(qa)·pb（罗德里格斯式 v' = v + 2w(qv×v) + 2(qv×(qv×v))）
  const double cx = ay * z2 - az * y2;
  const double cy = az * x2 - ax * z2;
  const double cz = ax * y2 - ay * x2;
  const double rx = x2 + 2.0 * (aw * cx + (ay * cz - az * cy));
  const double ry = y2 + 2.0 * (aw * cy + (az * cx - ax * cz));
  return Pose2D{x1 + rx, y1 + ry,
    std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))};
}

std::optional<MapPose> lookup_map_base(
  const std::shared_ptr<tf2_ros::Buffer> & buffer,
  const geometry_msgs::msg::Pose * odom_pose,
  bool allow_odom_fallback)
{
  const auto t_mo = tf_latest(buffer, "map", "odom");
  if (!t_mo) {
    // map->odom 缺失时试整链直查（建图初期 slam_toolbox 可能直接给 map->base）
    const auto direct = tf_latest(buffer, "map", "base_footprint");
    if (direct) {
      return MapPose{to_xyaw(*direct), false};
    }
    const auto direct_link = tf_latest(buffer, "map", "base_link");
    if (direct_link) {
      return MapPose{to_xyaw(*direct_link), false};
    }
    // 连 map 系都没有：建图刚起的瞬间 map≈odom，可以拿 /odom 顶一下，
    // 但必须标成近似，调用方要能区分。
    if (allow_odom_fallback && odom_pose) {
      const auto & p = odom_pose->position;
      const auto & q = odom_pose->orientation;
      return MapPose{Pose2D{p.x, p.y,
        std::atan2(2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))}, true};
    }
    return std::nullopt;
  }
  auto base = tf_latest(buffer, "odom", "base_footprint");
  if (!base) {
    base = tf_latest(buffer, "odom", "base_link");
  }
  if (base) {
    return MapPose{compose(*t_mo, *base), false};
  }
  // odom->base 的 TF 断了但 map->odom 还在：/odom 消息本身就是 odom->base，
  // 乘上 map->odom 才是 map 坐标。
  if (allow_odom_fallback && odom_pose) {
    const auto & p = odom_pose->position;
    const auto & q = odom_pose->orientation;
    const std::array<double, 7> as_tf{p.x, p.y, p.z, q.x, q.y, q.z, q.w};
    return MapPose{compose(*t_mo, as_tf), true};
  }
  return std::nullopt;
}

}  // namespace cerberus_probe_cpp
