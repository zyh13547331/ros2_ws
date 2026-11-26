// 深度图里的「非地面」最近障碍。
//
// 为什么不用 /semantic_obstacles：那个节点会在每个目标脚下铺一片半径 1.0m
// 的实心地面圆盘（disc_enabled + margin_person），跟随对象本人就会在车前
// 0m 处产生「障碍」，直接把跟随锁死。
//
// 判据：同一像素行上，地面理论距离是 camera_height/sin(θ)；
// 实测深度明显小于它，说明该方向站着高于地面的东西（椅子/桌腿/鞋）。
// 只统计目标框左右以外的列，避免把人腿当成障碍。
#pragma once

#include "cerberus_follow_cpp/depth_frame.hpp"

namespace cerberus_follow_cpp
{
struct ObstacleConfig
{
  double camera_height = 0.135;
  double depth_min = 0.60;
  double depth_max = 6.0;
  double depth_units = 0.001;
  int stride = 4;
  double ground_ratio = 0.75;
  double margin = 0.25;
  int min_points = 8;
  int box_margin_px = 24;
};

// 返回非地面障碍的最近距离；没有则返回 false。
//
// target 为目标框（用于剔除人腿），可为空指针表示不剔除任何列。
bool nearest_obstacle(
  const DepthFrame & depth, const Intrinsics & intr,
  const BoxPx * target, const ObstacleConfig & cfg, double & out);

}  // namespace cerberus_follow_cpp