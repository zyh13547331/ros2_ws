// map 系车位姿查询：取 TF map->odom、odom->base 各自 latest 再手动复合。
//
// 旧实现的坑（Python 版注释原文）：直接 lookup_transform('map','base_footprint',
// Time()) 在本系统会报 extrapolation —— map->odom（slam_toolbox 低频发）和
// odom->base（EKF 50Hz）时间戳不对齐，tf2 拼接时要外推就失败。改成两段各取
// 自己 latest（不外推），再复合 T_map_base = T_map_odom ⊗ T_odom_base。
#pragma once

#include <array>
#include <memory>
#include <optional>

#include "geometry_msgs/msg/pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_ros/buffer.hpp"

namespace cerberus_probe_cpp
{

struct Pose2D
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

// 取 a->b 的最新变换，返回 {x,y,z,qx,qy,qz,qw}；缺失返回空
std::optional<std::array<double, 7>> tf_latest(
  const std::shared_ptr<tf2_ros::Buffer> & buffer,
  const std::string & from, const std::string & to);

Pose2D to_xyaw(const std::array<double, 7> & t);

// 复合两个变换 T1∘T2（先 T2 后 T1 作用），只取 yaw
Pose2D compose(const std::array<double, 7> & t1, const std::array<double, 7> & t2);

// 车在 map 系的位姿。
// allow_odom_fallback：TF map->odom 还在、只是 odom->base 断了时，允许用
// /odom 消息补 odom->base。注意 /odom 只是 odom 系姿态，必须再乘一次
// map->odom 才在 map 系 —— 实测两者可差 1m / 100°，直接拿 /odom 当
// map 坐标就会"网页位置和地图位置对不上"。
struct MapPose
{
  Pose2D pose;
  bool from_odom = false;   // true = /odom 兜底出来的近似值
};

std::optional<MapPose> lookup_map_base(
  const std::shared_ptr<tf2_ros::Buffer> & buffer,
  const geometry_msgs::msg::Pose * odom_pose,
  bool allow_odom_fallback);

}  // namespace cerberus_probe_cpp
