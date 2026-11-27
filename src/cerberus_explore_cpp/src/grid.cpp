#include "cerberus_explore_cpp/grid.hpp"

#include <cmath>

namespace cerberus_explore_cpp
{

bool Grid::worldToCell(double wx, double wy, int & cx, int & cy) const
{
  if (resolution <= 0.0) {
    cx = 0;
    cy = 0;
    return false;
  }
  cx = static_cast<int>(std::floor((wx - origin_x) / resolution));
  cy = static_cast<int>(std::floor((wy - origin_y) / resolution));
  return inside(cx, cy);
}

void Grid::cellCenter(int cx, int cy, double & wx, double & wy) const
{
  wx = origin_x + (cx + 0.5) * resolution;
  wy = origin_y + (cy + 0.5) * resolution;
}

Grid makeGrid(const nav_msgs::msg::OccupancyGrid & msg)
{
  Grid g;
  g.width = static_cast<int>(msg.info.width);
  g.height = static_cast<int>(msg.info.height);
  g.resolution = msg.info.resolution > 0.0F
    ? static_cast<double>(msg.info.resolution) : 0.05;
  g.origin_x = msg.info.origin.position.x;
  g.origin_y = msg.info.origin.position.y;
  if (msg.data.size() != static_cast<size_t>(g.width) * g.height) {
    g.width = 0;
    g.height = 0;
    return g;
  }
  g.cells.resize(msg.data.size());
  for (size_t i = 0; i < msg.data.size(); ++i) {
    g.cells[i] = static_cast<int8_t>(msg.data[i]);
  }
  return g;
}

}  // namespace cerberus_explore_cpp
