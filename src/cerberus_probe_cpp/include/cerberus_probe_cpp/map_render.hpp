// /map 栅格图 -> PNG（叠加车位姿）。
// 1:1 移植自 ros_probe.py 的 _render_map_png / _world_to_px / _draw_robot。
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"

#include "cerberus_probe_cpp/pose.hpp"

namespace cerberus_probe_cpp
{

struct RenderMeta
{
  bool has_map = false;
  int width = 0;
  int height = 0;
  double resolution = 0.0;
  double origin_x = 0.0;
  double origin_y = 0.0;
  std::optional<Pose2D> robot;
};

// 把 OccupancyGrid 渲染成 PNG。
// scale>1 时用整数倍最近邻放大（小图在卡片/全屏里清楚不糊）。
std::string render_map_png(
  const nav_msgs::msg::OccupancyGrid & grid,
  const std::optional<Pose2D> & robot,
  int scale, RenderMeta * meta);

// 世界坐标 -> 像素坐标；落在图外返回 false
bool world_to_px(double x, double y, double ox, double oy, double res,
  int w, int h, int & px, int & py);

// 在 RGB 图上画车位姿（三角朝向）
void draw_robot(std::vector<uint8_t> & rgb, int w, int h,
  const Pose2D & pose, double ox, double oy, double res,
  double radius_m = 0.22);

}  // namespace cerberus_probe_cpp
