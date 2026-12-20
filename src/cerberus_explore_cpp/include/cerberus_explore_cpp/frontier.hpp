// 探索算法的纯函数部分：不依赖 ROS，能被 --selftest 直接调用。
//
// 一个周期 = 边界掩膜 -> 聚类 -> 从机器人位姿做一次测地 BFS -> 选点。
// 269x356 的图在 RDK X5 上实测约 9 ms（0.05 m 全分辨率），1 Hz 下可忽略。
#pragma once

#include <cstdint>
#include <vector>

#include "cerberus_explore_cpp/blacklist.hpp"
#include "cerberus_explore_cpp/grid.hpp"

namespace cerberus_explore_cpp
{

// 距离类参数一律用米：地图分辨率由 slam 的 yaml 决定，不能在初始化时写死成格数。
struct ExploreParams
{
  int min_frontier_cells = 10;      // 格数（分辨率无关）
  double min_goal_distance = 0.5;   // m
  double max_goal_distance = 8.0;   // m
  double goal_clearance = 0.28;     // m，终点离障碍的最小距离（car_v3 内切半径 0.202 的余量）
  double switch_hysteresis = 0.20;  // 新目标要比当前近 20% 才换，防来回摆头
};

struct Cluster
{
  int size = 0;
  int best_cell = -1;   // 簇内离机器人测地最近的自由格（flat index），-1 = 不可达
  int best_dist = -1;   // 该格的测地距离（格）
  double cx = 0.0;      // 簇质心（世界坐标），只用来决定终点朝向
  double cy = 0.0;
};

struct GoalChoice
{
  bool valid = false;
  int cell = -1;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double distance = 0.0;   // 测地距离（m）
};

// 自由格且 8 邻域含未知格。
std::vector<uint8_t> frontierMask(const Grid & g);

// 从 start_cell 在自由格上做 4 邻域 BFS，返回每格步数（-1 = 不可达）。
std::vector<int32_t> geodesicDistance(const Grid & g, int start_cell);

// 4 邻域聚类，丢掉小于 min_cells 的簇。
std::vector<Cluster> findClusters(
  const Grid & g, const std::vector<uint8_t> & mask,
  const std::vector<int32_t> & dist, int min_cells);

// 选一个目标：测地最近、未被拉黑、终点留足离障碍间隙的边界簇。
GoalChoice selectGoal(
  const Grid & g, const std::vector<Cluster> & clusters,
  const ExploreParams & params, double robot_x, double robot_y,
  const Blacklist & blacklist, double now);

// 目标附近是否还有未探索边界（用来判断"这个目标已经被探掉了"）。
bool frontierNear(
  const Grid & g, const std::vector<uint8_t> & mask,
  double goal_x, double goal_y, double radius_m);

// 机器人所在格不是自由格时（地图滞后、刚被障碍占住）的兜底：
// 返回半径内最近的自由格，找不到返回 -1。
int nearestFreeCell(const Grid & g, double x, double y, double max_radius_m);

}  // namespace cerberus_explore_cpp
