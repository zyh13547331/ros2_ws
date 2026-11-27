// 只读栅格视图。
//
// slam_toolbox 长图时 OccupancyGrid 的 origin / width / height 每帧都可能变，
// 所以每收到一帧就整份重建，绝不跨周期缓存 cell 下标（黑名单一律存世界坐标）。
#pragma once

#include <cstdint>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>

namespace cerberus_explore_cpp
{

struct Grid
{
  int width = 0;
  int height = 0;
  double resolution = 0.05;
  double origin_x = 0.0;
  double origin_y = 0.0;
  // 0 = free，>= 50 = occupied，< 0 = unknown
  std::vector<int8_t> cells;

  bool valid() const {return width > 0 && height > 0 && !cells.empty();}
  bool inside(int cx, int cy) const
  {
    return cx >= 0 && cy >= 0 && cx < width && cy < height;
  }
  int index(int cx, int cy) const {return cy * width + cx;}
  int8_t at(int cx, int cy) const {return cells[static_cast<size_t>(index(cx, cy))];}
  bool isFree(int cx, int cy) const {return at(cx, cy) == 0;}
  bool isOccupied(int cx, int cy) const {return at(cx, cy) >= 50;}
  bool isUnknown(int cx, int cy) const {return at(cx, cy) < 0;}

  // 世界坐标 -> 格下标；越界返回 false。
  bool worldToCell(double wx, double wy, int & cx, int & cy) const;
  // 格中心的世界坐标。
  void cellCenter(int cx, int cy, double & wx, double & wy) const;
};

// 只支持 origin 无旋转的栅格（slam_toolbox / map_server 都是这样）。
Grid makeGrid(const nav_msgs::msg::OccupancyGrid & msg);

}  // namespace cerberus_explore_cpp
