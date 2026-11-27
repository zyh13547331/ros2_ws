// 目标黑名单：某个点周围一段时间内不再选为目标。
//
// 存在意义是门坎、玻璃、家具底下这些"到了也探不出来"的地方——没有它，
// 车会在同一个边界上反复规划-失败-再规划，一次探索就卡死在那儿。
#pragma once

#include <cstddef>
#include <utility>
#include <vector>

namespace cerberus_explore_cpp
{

// 一律存世界坐标：slam 长图时栅格 origin 会平移，存 cell 下标会整体错位。
class Blacklist
{
public:
  void add(double x, double y, double radius_m, double ttl_s, double now);
  bool blocked(double x, double y, double now) const;
  void prune(double now);

  std::size_t size() const {return items_.size();}
  std::vector<std::pair<double, double>> points() const;

private:
  struct Entry
  {
    double x = 0.0;
    double y = 0.0;
    double radius = 1.0;
    double expire = 0.0;
  };

  std::vector<Entry> items_;
};

}  // namespace cerberus_explore_cpp
