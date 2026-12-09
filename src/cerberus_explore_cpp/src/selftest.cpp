// 合成地图用例：不依赖 ROS、不依赖 gtest，一条命令在车下就能跑。
//
//   ros2 run cerberus_explore_cpp explore_node --selftest
//
// 用例覆盖的都不是"能跑就行"，而是踩过/会踩的点：
// 不可达边界、测地 vs 欧氏、窄缝、黑名单 TTL、地图 origin 平移。
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "cerberus_explore_cpp/blacklist.hpp"
#include "cerberus_explore_cpp/frontier.hpp"
#include "cerberus_explore_cpp/grid.hpp"

namespace cerberus_explore_cpp
{
namespace
{

constexpr double kRes = 0.05;
int g_failures = 0;

std::string num(double value)
{
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.2f", value);
  return buf;
}

void expect(bool ok, const char * name, const std::string & detail = std::string())
{
  std::printf("%s %-44s %s\n", ok ? "[PASS]" : "[FAIL]", name, detail.c_str());
  if (!ok) {
    ++g_failures;
  }
}

// 全 unknown 的空白图。
Grid makeBlank(double w_m, double h_m, double origin_x = 0.0, double origin_y = 0.0)
{
  Grid g;
  g.width = static_cast<int>(std::lround(w_m / kRes));
  g.height = static_cast<int>(std::lround(h_m / kRes));
  g.resolution = kRes;
  g.origin_x = origin_x;
  g.origin_y = origin_y;
  g.cells.assign(static_cast<size_t>(g.width) * g.height, -1);
  return g;
}

// 按世界坐标填矩形。用世界坐标而不是下标，是为了让 origin 平移的用例
// 复用同一段代码。
void fillRect(Grid & g, double x0, double y0, double x1, double y1, int8_t value)
{
  for (int cy = 0; cy < g.height; ++cy) {
    for (int cx = 0; cx < g.width; ++cx) {
      double wx = 0.0;
      double wy = 0.0;
      g.cellCenter(cx, cy, wx, wy);
      if (wx >= x0 && wx <= x1 && wy >= y0 && wy <= y1) {
        g.cells[g.index(cx, cy)] = value;
      }
    }
  }
}

// 一整块墙里挖出自由区：这样房间四周是 occupied，只有显式打的 unknown
// 补丁才会产生边界，用例里的预期才好写。
Grid makeRoom(double w_m, double h_m, double origin_x = 0.0, double origin_y = 0.0)
{
  Grid g = makeBlank(w_m, h_m, origin_x, origin_y);
  fillRect(g, origin_x, origin_y, origin_x + w_m, origin_y + h_m, 100);
  fillRect(
    g, origin_x + 0.5, origin_y + 0.5,
    origin_x + w_m - 0.5, origin_y + h_m - 0.5, 0);
  return g;
}

struct Outcome
{
  size_t clusters = 0;
  size_t unreachable = 0;
  GoalChoice goal;
};

Outcome analyse(
  const Grid & g, const ExploreParams & params, double robot_x, double robot_y,
  const Blacklist & blacklist = Blacklist(), double now = 0.0)
{
  Outcome out;
  const auto mask = frontierMask(g);
  const int start = nearestFreeCell(g, robot_x, robot_y, 0.30);
  if (start < 0) {
    return out;
  }
  const auto dist = geodesicDistance(g, start);
  const auto clusters = findClusters(g, mask, dist, params.min_frontier_cells);
  out.clusters = clusters.size();
  for (const Cluster & cluster : clusters) {
    if (cluster.best_cell < 0) {
      ++out.unreachable;
    }
  }
  out.goal = selectGoal(
    g, clusters, params, robot_x, robot_y, blacklist, now);
  return out;
}

}  // namespace

int runSelftest()
{
  ExploreParams params;

  // 1) 单房间：机器人居中，一侧有未探索区域。
  {
    Grid g = makeRoom(8.0, 8.0);
    fillRect(g, 7.2, 3.0, 7.4, 5.0, -1);
    const Outcome r = analyse(g, params, 2.0, 4.0);
    expect(r.clusters >= 1, "single_room: 找到边界簇",
      "clusters=" + std::to_string(r.clusters));
    expect(r.goal.valid, "single_room: 选出目标");
    expect(r.goal.valid && r.goal.x > 6.0, "single_room: 目标朝未知区",
      "x=" + num(r.goal.x));
    int goal_cell = -1;
    if (r.goal.valid) {
      int cx = 0;
      int cy = 0;
      g.worldToCell(r.goal.x, r.goal.y, cx, cy);
      goal_cell = g.index(cx, cy);
    }
    expect(
      goal_cell >= 0 && g.cells[goal_cell] == 0, "single_room: 目标格是自由格");
  }

  // 2) 被墙围住的自由小室：欧氏可能更近，但不可达，必须跳过。
  {
    Grid g = makeRoom(10.0, 10.0);
    fillRect(g, 5.0, 3.5, 5.2, 4.5, -1);    // 可达的边界
    fillRect(g, 4.0, 6.0, 6.0, 8.0, 100);   // 小室外墙
    fillRect(g, 4.5, 6.5, 5.5, 7.5, 0);     // 小室内部自由
    fillRect(g, 5.2, 6.9, 5.4, 7.1, -1);    // 小室内打 unknown -> 不可达边界
    const Outcome r = analyse(g, params, 1.5, 1.5);
    expect(r.unreachable >= 1, "pocket: 存在不可达边界簇",
      "unreachable=" + std::to_string(r.unreachable) +
      " clusters=" + std::to_string(r.clusters));
    expect(r.goal.valid, "pocket: 仍然选出可达目标");
    const double to_pocket = r.goal.valid
      ? std::hypot(r.goal.x - 5.3, r.goal.y - 7.0) : 0.0;
    expect(r.goal.valid && to_pocket > 1.0, "pocket: 没选被墙围住的点",
      "dist=" + num(to_pocket));
  }

  // 3) 测地 vs 欧氏：墙后的边界欧氏更近（1.9 m），但要绕一整面墙。
  {
    Grid g = makeRoom(12.0, 12.0);
    fillRect(g, 3.0, 0.5, 3.2, 11.0, 100);  // 墙，只有 y > 11.0 的窄口能过去
    fillRect(g, 3.3, 1.0, 3.5, 2.0, -1);    // 墙后边界（欧氏 1.9 m，测地 21 m）
    fillRect(g, 2.0, 6.0, 2.2, 7.0, -1);    // 同侧边界（欧氏 4.5 m，测地 5.0 m）
    ExploreParams wide = params;
    wide.max_goal_distance = 30.0;          // 只比较远近，不让距离上限搅局
    const Outcome r = analyse(g, wide, 1.5, 1.5);
    expect(r.goal.valid, "geodesic: 选出目标");
    expect(r.goal.valid && r.goal.x < 2.6, "geodesic: 选了同侧的那个",
      "x=" + num(r.goal.x));
    expect(r.goal.valid && r.goal.distance < 6.0, "geodesic: 距离不含绕墙",
      "dist=" + num(r.goal.distance));
  }

  // 4) 全封闭：没有 unknown，不该出目标（对应节点判 finished）。
  {
    Grid g = makeRoom(6.0, 6.0);
    const Outcome r = analyse(g, params, 3.0, 3.0);
    expect(r.clusters == 0 && !r.goal.valid, "closed_room: 无边界不出目标",
      "clusters=" + std::to_string(r.clusters));
  }

  // 5) 碎边界：单个 unknown 格形成的 8 格边界小于 min_frontier_cells。
  {
    Grid g = makeRoom(8.0, 8.0);
    fillRect(g, 5.0, 4.0, 5.04, 4.04, -1);
    const Outcome r = analyse(g, params, 2.0, 4.0);
    expect(r.clusters == 0, "small_frontier: 碎边界被滤掉",
      "clusters=" + std::to_string(r.clusters));
  }

  // 6) 黑名单：拉黑后不选，TTL 到期后恢复。
  {
    Grid g = makeRoom(8.0, 8.0);
    fillRect(g, 7.2, 3.0, 7.4, 5.0, -1);
    const Outcome r0 = analyse(g, params, 2.0, 4.0);
    expect(r0.goal.valid, "blacklist: 先有一个目标");
    Blacklist blacklist;
    blacklist.add(r0.goal.x, r0.goal.y, 0.8, 180.0, 0.0);
    const Outcome r1 = analyse(g, params, 2.0, 4.0, blacklist, 1.0);
    expect(!r1.goal.valid, "blacklist: 拉黑期间不再选它");
    const Outcome r2 = analyse(g, params, 2.0, 4.0, blacklist, 200.0);
    expect(r2.goal.valid, "blacklist: TTL 到期后恢复");
  }

  // 7) 窄缝：0.15 m 缝底的边界要跳过，否则 Nav2 只会 ABORT。
  {
    Grid g = makeRoom(10.0, 10.0);
    fillRect(g, 3.0, 3.0, 5.0, 7.0, 100);
    fillRect(g, 5.15, 3.0, 7.0, 7.0, 100);
    fillRect(g, 5.0, 2.9, 5.15, 3.0, -1);   // 缝底的边界
    fillRect(g, 8.5, 1.0, 8.7, 2.0, -1);    // 正常的边界
    const Outcome r = analyse(g, params, 1.5, 1.5);
    expect(r.goal.valid, "clearance: 选出正常目标");
    const double to_slot = r.goal.valid ? std::fabs(r.goal.x - 5.07) : 0.0;
    expect(r.goal.valid && to_slot > 1.0, "clearance: 没选 0.15 m 窄缝里的点",
      "x=" + num(r.goal.x));
  }

  // 8) 地图 origin / 尺寸不同：同一段世界区域必须给出一致的目标。
  {
    Grid small = makeRoom(8.0, 8.0, 0.0, 0.0);
    fillRect(small, 7.2, 3.0, 7.4, 5.0, -1);
    Grid shifted = makeRoom(10.0, 10.0, -1.0, -1.0);
    fillRect(shifted, 7.2, 3.0, 7.4, 5.0, -1);
    const Outcome a = analyse(small, params, 2.0, 4.0);
    const Outcome b = analyse(shifted, params, 2.0, 4.0);
    expect(a.goal.valid && b.goal.valid, "origin: 两张图都出目标");
    const double delta = (a.goal.valid && b.goal.valid)
      ? std::hypot(a.goal.x - b.goal.x, a.goal.y - b.goal.y) : 99.0;
    expect(delta < 0.35, "origin: 同一世界点目标一致", "delta=" + num(delta));
  }

  // 9) 机器人不在已知自由格上时的兜底。
  {
    Grid g = makeRoom(8.0, 8.0);
    fillRect(g, 3.9, 3.9, 4.1, 4.1, 100);   // 机器人正压在一个小障碍上
    const int idx = nearestFreeCell(g, 4.0, 4.0, 0.30);
    expect(idx >= 0 && g.cells[idx] == 0, "off_map: 就近找到自由格");
    const int nowhere = nearestFreeCell(g, -5.0, -5.0, 0.30);
    expect(nowhere < 0, "off_map: 图外找不到就返回 -1");
  }

  // 10) 目标距离的下限不变式 —— 这是 2026-12-09 实测踩坑后加的最重要一条：
  //     无论地图多小，都绝不能发出「Nav2 必然 ABORT」的目标。
  //
  //     背景：原来兜底放宽到 0.1 m，选出 0.3 m 的目标，Nav2 报
  //       "No valid trajectories out of 156!" -> "Controller patience exceeded"
  //       -> bt_navigator "Goal failed" (code=6)
  //     原因是 DWB 的 min_vel_x(0.10) × sim_time(1.6) = 至少前进 0.16 m，
  //     加上 GoalChecker 的 xy_goal_tolerance(0.15)，目标比 0.31 m 还近时
  //     每条候选轨迹的终点都越过目标 → 全部判无效。
  //
  //     所以这里不断言"小地图一定能出目标"，而是断言"出的目标必须走得完"。
  //     0.45 m 见方的自由区，边界离中心最多 0.32 m，落在危险区，
  //     正确行为是**不出目标**，交给上层 finish_min_known_m2 继续等。
  {
    Grid g = makeBlank(6.0, 6.0);           // 全 unknown
    fillRect(g, 2.5, 2.5, 2.95, 2.95, 0);   // 0.45 m 见方
    const Outcome r = analyse(g, params, 2.72, 2.72);
    expect(r.clusters >= 1, "tiny_map: 找到边界簇",
      "clusters=" + std::to_string(r.clusters));
    const bool safe = !r.goal.valid || r.goal.distance >= 0.35;
    expect(safe, "tiny_map: 不发出 Nav2 必然失败的近距离目标",
      r.goal.valid ? ("dist=" + num(r.goal.distance)) : "无目标");
  }

  // 11) 反例：自由区比兜底距离还小时宁可不发目标，交给调用方继续等待，
  //     而不是谎报探索完成。
  {
    Grid g = makeBlank(4.0, 4.0);
    fillRect(g, 2.0, 2.0, 2.3, 2.3, 0);     // 只有 0.3 m
    const Outcome r = analyse(g, params, 2.15, 2.15);
    expect(!r.goal.valid, "too_small: 自由区小于兜底距离时不出目标");
  }

  if (g_failures == 0) {
    std::printf("\n全部通过（11 组用例）\n");
    return 0;
  }
  std::printf("\n%d 项失败\n", g_failures);
  return 1;
}

}  // namespace cerberus_explore_cpp
