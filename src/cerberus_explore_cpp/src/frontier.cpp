#include "cerberus_explore_cpp/frontier.hpp"

#include <algorithm>
#include <cmath>
#include <deque>

namespace cerberus_explore_cpp
{
namespace
{

bool touchesUnknown(const Grid & g, int cx, int cy)
{
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      if (dx == 0 && dy == 0) {
        continue;
      }
      if (g.inside(cx + dx, cy + dy) && g.isUnknown(cx + dx, cy + dy)) {
        return true;
      }
    }
  }
  return false;
}

// 该格到最近障碍的切比雪夫距离（格）。窗口内没有障碍返回 max_r。
int clearanceCells(const Grid & g, int cx, int cy, int max_r)
{
  for (int r = 1; r <= max_r; ++r) {
    for (int dy = -r; dy <= r; ++dy) {
      for (int dx = -r; dx <= r; ++dx) {
        if (std::max(std::abs(dx), std::abs(dy)) != r) {
          continue;
        }
        const int x = cx + dx;
        const int y = cy + dy;
        if (!g.inside(x, y) || g.isOccupied(x, y)) {
          return r - 1;
        }
      }
    }
  }
  return max_r;
}

}  // namespace

std::vector<uint8_t> frontierMask(const Grid & g)
{
  std::vector<uint8_t> mask(static_cast<size_t>(g.width) * g.height, 0);
  for (int cy = 0; cy < g.height; ++cy) {
    const int row = cy * g.width;
    for (int cx = 0; cx < g.width; ++cx) {
      if (g.cells[row + cx] != 0) {
        continue;
      }
      if (touchesUnknown(g, cx, cy)) {
        mask[row + cx] = 1;
      }
    }
  }
  return mask;
}

std::vector<int32_t> geodesicDistance(const Grid & g, int start_cell)
{
  std::vector<int32_t> dist(static_cast<size_t>(g.width) * g.height, -1);
  if (start_cell < 0 || start_cell >= static_cast<int>(dist.size())) {
    return dist;
  }
  // 机器人不在已知自由格上时直接返回全 -1，调用方先用 nearestFreeCell 兜底。
  if (g.cells[start_cell] != 0) {
    return dist;
  }
  const int width = g.width;
  const int height = g.height;
  std::deque<int> queue;
  dist[start_cell] = 0;
  queue.push_back(start_cell);
  while (!queue.empty()) {
    const int c = queue.front();
    queue.pop_front();
    const int next = dist[c] + 1;
    const int cy = c / width;
    const int cx = c - cy * width;
    if (cx > 0 && g.cells[c - 1] == 0 && dist[c - 1] < 0) {
      dist[c - 1] = next;
      queue.push_back(c - 1);
    }
    if (cx + 1 < width && g.cells[c + 1] == 0 && dist[c + 1] < 0) {
      dist[c + 1] = next;
      queue.push_back(c + 1);
    }
    if (cy > 0 && g.cells[c - width] == 0 && dist[c - width] < 0) {
      dist[c - width] = next;
      queue.push_back(c - width);
    }
    if (cy + 1 < height && g.cells[c + width] == 0 && dist[c + width] < 0) {
      dist[c + width] = next;
      queue.push_back(c + width);
    }
  }
  return dist;
}

std::vector<Cluster> findClusters(
  const Grid & g, const std::vector<uint8_t> & mask,
  const std::vector<int32_t> & dist, int min_cells)
{
  std::vector<Cluster> clusters;
  if (mask.size() != g.cells.size() || dist.size() != g.cells.size()) {
    return clusters;
  }
  const int width = g.width;
  std::vector<uint8_t> seen(mask.size(), 0);
  std::deque<int> queue;
  for (int start = 0; start < static_cast<int>(mask.size()); ++start) {
    if (mask[start] == 0 || seen[start] != 0) {
      continue;
    }
    Cluster cluster;
    long sum_x = 0;
    long sum_y = 0;
    seen[start] = 1;
    queue.push_back(start);
    while (!queue.empty()) {
      const int c = queue.front();
      queue.pop_front();
      ++cluster.size;
      const int cy = c / width;
      const int cx = c - cy * width;
      sum_x += cx;
      sum_y += cy;
      if (dist[c] >= 0 && (cluster.best_cell < 0 || dist[c] < cluster.best_dist)) {
        cluster.best_cell = c;
        cluster.best_dist = dist[c];
      }
      if (cx > 0 && mask[c - 1] != 0 && seen[c - 1] == 0) {
        seen[c - 1] = 1;
        queue.push_back(c - 1);
      }
      if (cx + 1 < width && mask[c + 1] != 0 && seen[c + 1] == 0) {
        seen[c + 1] = 1;
        queue.push_back(c + 1);
      }
      if (cy > 0 && mask[c - width] != 0 && seen[c - width] == 0) {
        seen[c - width] = 1;
        queue.push_back(c - width);
      }
      if (cy + 1 < g.height && mask[c + width] != 0 && seen[c + width] == 0) {
        seen[c + width] = 1;
        queue.push_back(c + width);
      }
    }
    if (cluster.size < min_cells) {
      continue;
    }
    const double n = static_cast<double>(cluster.size);
    cluster.cx = g.origin_x + (static_cast<double>(sum_x) / n + 0.5) * g.resolution;
    cluster.cy = g.origin_y + (static_cast<double>(sum_y) / n + 0.5) * g.resolution;
    clusters.push_back(cluster);
  }
  return clusters;
}

namespace
{

// 一趟选点：min_cells 由调用方给（正常档 / 起步兜底档）。
GoalChoice selectOnce(
  const Grid & g, const std::vector<Cluster> & clusters,
  const ExploreParams & params, const Blacklist & blacklist, double now,
  int min_cells, int max_cells, int clearance_cells)
{
  GoalChoice best;
  for (const Cluster & cluster : clusters) {
    // 簇内没有可达格 = 被墙/家具隔开，欧氏再近也不选。
    if (cluster.best_cell < 0) {
      continue;
    }
    if (cluster.best_dist < min_cells) {
      continue;
    }
    if (cluster.best_dist > max_cells) {
      continue;
    }
    const int cy = cluster.best_cell / g.width;
    const int cx = cluster.best_cell - cy * g.width;

    // 终点细化：候选格周围 3 格内挑离障碍最远的自由格，避免终点落进
    // costmap 的 inflation 里（那会让 planner 直接 ABORT）。
    int goal_x = cx;
    int goal_y = cy;
    int goal_clear = clearanceCells(g, cx, cy, clearance_cells);
    for (int dy = -3; dy <= 3; ++dy) {
      for (int dx = -3; dx <= 3; ++dx) {
        const int x = cx + dx;
        const int y = cy + dy;
        if (!g.inside(x, y) || !g.isFree(x, y)) {
          continue;
        }
        const int clear = clearanceCells(g, x, y, clearance_cells);
        if (clear > goal_clear) {
          goal_clear = clear;
          goal_x = x;
          goal_y = y;
        }
      }
    }
    if (goal_clear < clearance_cells) {
      continue;                      // 太窄，Nav2 也进不去
    }

    double wx = 0.0;
    double wy = 0.0;
    g.cellCenter(goal_x, goal_y, wx, wy);
    if (blacklist.blocked(wx, wy, now)) {
      continue;
    }
    const double distance = cluster.best_dist * g.resolution;
    // 滞后：新候选没比当前近 20% 以上就不换，否则两个等距边界会让车来回摆头。
    if (best.valid && distance > best.distance * (1.0 - params.switch_hysteresis)) {
      continue;
    }
    best.valid = true;
    best.cell = g.index(goal_x, goal_y);
    best.x = wx;
    best.y = wy;
    best.distance = distance;
    best.yaw = std::atan2(cluster.cy - wy, cluster.cx - wx);
    if (!std::isfinite(best.yaw)) {
      best.yaw = 0.0;
    }
  }
  return best;
}

}  // namespace

GoalChoice selectGoal(
  const Grid & g, const std::vector<Cluster> & clusters,
  const ExploreParams & params, double robot_x, double robot_y,
  const Blacklist & blacklist, double now)
{
  (void)robot_x;
  (void)robot_y;
  const double res = std::max(g.resolution, 1e-3);
  const int min_cells = std::max(
    1, static_cast<int>(std::lround(params.min_goal_distance / res)));
  const int max_cells = std::max(
    min_cells, static_cast<int>(std::lround(params.max_goal_distance / res)));
  const int clearance_cells = std::max(
    1, static_cast<int>(std::ceil(params.goal_clearance / res)));

  GoalChoice best = selectOnce(
    g, clusters, params, blacklist, now, min_cells, max_cells, clearance_cells);
  if (!best.valid) {
    // 起步兜底：刚建图头几秒已建区域可能只有一两平米，最近的边界就在
    // 0.3~0.6 m 外。此时若因为"比 min_goal_distance 还近"直接判结束，
    // 探索永远起不来。
    //
    // 【2026-12-09 实测踩坑】原来这里放宽到 2 格 = 0.1 m，结果 Nav2 直接
    // ABORT：DWB 的 min_vel_x=0.10、sim_time=1.6 s，每条候选轨迹至少前进
    // 0.16 m；当目标只有 0.3 m 时所有轨迹终点都越过 GoalChecker 的
    // xy_goal_tolerance(0.15)，于是 156 条全是无效轨迹 ——
    //   "No valid trajectories out of 156!" -> "Controller patience exceeded"
    //   -> bt_navigator "Goal failed" (code=6)
    // 兜底距离必须同时满足两个约束：
    //   下界 —— 大于 DWB 一段轨迹能走的最短距离 + GoalChecker 容差，
    //           否则 156 条候选轨迹全部越过目标，Nav2 直接 ABORT。
    //           算一下：min_vel_x 0.10 × sim_time 1.6 = 0.16，
    //           加 xy_goal_tolerance 0.15 → 需要 > 0.31 m，取 0.40 m 留余量。
    //   上界 —— 必须小于 min_goal_distance(0.5)，否则"兜底"比主路径还严，
    //           这段代码永远不会触发，等于白写。
    // 0.40 m 落在 (0.31, 0.5) 区间里，两个条件都满足。
    const int safe_cells = static_cast<int>(std::lround(0.40 / res));
    const int fallback_cells = std::max(
      1, std::min(min_cells - 1, std::max(safe_cells, 1)));
    if (fallback_cells <= 1) {
      return best;                   // 地图太小，连 1 格都没有，交由上层等待
    }
    best = selectOnce(
      g, clusters, params, blacklist, now, fallback_cells, max_cells,
      clearance_cells);
  }
  return best;
}

bool frontierNear(
  const Grid & g, const std::vector<uint8_t> & mask,
  double goal_x, double goal_y, double radius_m)
{
  if (mask.size() != g.cells.size()) {
    return false;
  }
  int cx = 0;
  int cy = 0;
  g.worldToCell(goal_x, goal_y, cx, cy);   // 越界也按锚点算，下面统一判 inside
  const int r = std::max(
    1, static_cast<int>(std::ceil(radius_m / std::max(g.resolution, 1e-3))));
  for (int dy = -r; dy <= r; ++dy) {
    for (int dx = -r; dx <= r; ++dx) {
      const int x = cx + dx;
      const int y = cy + dy;
      if (!g.inside(x, y)) {
        continue;
      }
      if (mask[g.index(x, y)] != 0) {
        return true;
      }
    }
  }
  return false;
}

int nearestFreeCell(const Grid & g, double x, double y, double max_radius_m)
{
  int cx = 0;
  int cy = 0;
  g.worldToCell(x, y, cx, cy);
  if (g.inside(cx, cy) && g.isFree(cx, cy)) {
    return g.index(cx, cy);
  }
  const int r = std::max(
    1, static_cast<int>(std::ceil(max_radius_m / std::max(g.resolution, 1e-3))));
  for (int ring = 1; ring <= r; ++ring) {
    for (int dy = -ring; dy <= ring; ++dy) {
      for (int dx = -ring; dx <= ring; ++dx) {
        if (std::max(std::abs(dx), std::abs(dy)) != ring) {
          continue;
        }
        const int nx = cx + dx;
        const int ny = cy + dy;
        if (g.inside(nx, ny) && g.isFree(nx, ny)) {
          return g.index(nx, ny);
        }
      }
    }
  }
  return -1;
}

}  // namespace cerberus_explore_cpp
