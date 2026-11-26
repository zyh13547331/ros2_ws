// 速度源表 + 兜底限幅。
//
// 单独拆出来的理由：源表是「模式 -> 话题」的唯一真相，限幅是底盘前的
// 最后一道闸。两件事都不依赖 ROS，可以脱离节点单独想清楚、单独测。
#pragma once

#include <map>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>

#include "cerberus_task_cpp/mode_params.hpp"

namespace cerberus_task_cpp
{
using Twist = geometry_msgs::msg::Twist;

// 限幅配置。
struct ClampLimits
{
  double max_linear = 0.50;
  double max_linear_reverse = 0.10;
  double max_angular = 0.80;
};

// 兜底限幅。各模式自己也会限，这里是最后一道，防止某个模式忘了。
//
// 差速底盘没有横移，linear.y 直接清零；姿态分量同理。
Twist clamp_twist(const Twist & src, const ClampLimits & lim);

// 一条 Twist 是否在要求车动起来（用于「非激活源仍在发速度」告警）。
bool is_moving(const Twist & tw, double eps = 1e-3);

// 模式 <-> 源话题 的双向表。
//
// 同一话题可能被多个模式共用（跟随/waypoint 都用 cmd_vel），
// 所以还要一份去重后的订阅列表 —— 否则会给同一话题建两个订阅者。
class SourceTable
{
public:
  // 默认表 == 参数默认值，让成员声明处可以先默认构造，等参数读出来再赋值。
    SourceTable();
    SourceTable(
    const std::string & follow, const std::string & waypoint,
    const std::string & teleop);

  // 该模式的速度源话题；模式不产生速度（idle/estop）返回空串。
  std::string topic_for(const std::string & mode) const;

  // 去重排序后的全部源话题（建订阅用）。
  const std::vector<std::string> & unique_topics() const {return unique_;}

  // 某个源话题的日志标签（仅用于日志）。
  static std::string label(const std::string & topic);

private:
  std::map<std::string, std::string> by_mode_;
  std::vector<std::string> unique_;
};

}  // namespace cerberus_task_cpp