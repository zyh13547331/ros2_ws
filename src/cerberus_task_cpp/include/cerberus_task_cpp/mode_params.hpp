// 模式仲裁器的参数与模式常量。
//
// 参数集中在一个结构体：仲裁器本体只做「选源 -> 限幅 -> 发布」，
// 想换速度源只改 yaml，不用碰代码。
#pragma once

#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace cerberus_task_cpp
{
// "保持视觉白名单不变"的哨兵。
//
// Python 版用这个占位名而不用空列表：rclpy 里 declare_parameter(name, [])
// 会把参数声明成 NOT_SET，取 value 直接抛 ParameterUninitializedException
// （切到 teleop 时整个节点崩过）。C++ 侧空数组本身没问题，但为了让
// 两版的 yaml 能互换，这里沿用同一个哨兵名，读取时过滤掉。
inline constexpr const char * kKeepClasses = "__keep__";

// 允许的模式。idle = 松开手刹但不给速度；estop = 软急停，拒绝任何速度。
// teleop = 远程人工接管，转发 cmd_vel_teleop（remote_bridge 发）。
// 没有 teleop 模式时，人工控制帧会被仲裁器当成「非激活源」丢掉并改发 0，
// 表现就是网页上按前进、车不动 —— 这是必须存在的第四个速度源。
inline constexpr const char * kIdle = "idle";
inline constexpr const char * kFollow = "follow";
inline constexpr const char * kWaypoint = "waypoint";
inline constexpr const char * kEstop = "estop";
inline constexpr const char * kTeleop = "teleop";

struct ModeParams
{
  std::string initial_mode = kIdle;

  // ---- 模式 -> 速度源话题 ----
  std::string source_follow = "cmd_vel";
  std::string source_waypoint = "cmd_vel";
  std::string source_teleop = "cmd_vel_teleop";
  std::string output_topic = "cmd_vel_mux";
  std::string cancel_topic = "/cerberus/nav/cancel";

  // ---- 节奏与安全 ----
  double control_rate = 20.0;
  double source_timeout = 0.4;
  double switch_blank = 0.5;
  double max_linear = 0.50;
  double max_linear_reverse = 0.10;
  double max_angular = 0.80;

  // ---- 视觉联动 ----
  bool auto_vision = true;
  bool vision_off_when_idle = true;
  std::vector<std::string> classes_follow;
  std::vector<std::string> classes_waypoint;
  std::vector<std::string> classes_teleop;
};

// 声明 + 读取全部参数。
ModeParams load_mode_params(rclcpp::Node & node);

// 模式名是否合法。
bool is_valid_mode(const std::string & mode);

// 该模式会向 Nav2 派发目标吗（离开时必须广播撤销）。
bool is_nav_mode(const std::string & mode);

}  // namespace cerberus_task_cpp