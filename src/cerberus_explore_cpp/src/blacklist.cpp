#include "cerberus_explore_cpp/blacklist.hpp"

#include <algorithm>
#include <cmath>

namespace cerberus_explore_cpp
{

void Blacklist::add(double x, double y, double radius_m, double ttl_s, double now)
{
  items_.push_back(Entry{x, y, radius_m, now + ttl_s});
}

bool Blacklist::blocked(double x, double y, double now) const
{
  for (const Entry & item : items_) {
    if (now >= item.expire) {
      continue;
    }
    if (std::hypot(x - item.x, y - item.y) <= item.radius) {
      return true;
    }
  }
  return false;
}

void Blacklist::prune(double now)
{
  items_.erase(
    std::remove_if(
      items_.begin(), items_.end(),
      [now](const Entry & item) {return now >= item.expire;}),
    items_.end());
}

std::vector<std::pair<double, double>> Blacklist::points() const
{
  std::vector<std::pair<double, double>> out;
  out.reserve(items_.size());
  for (const Entry & item : items_) {
    out.emplace_back(item.x, item.y);
  }
  return out;
}

}  // namespace cerberus_explore_cpp
