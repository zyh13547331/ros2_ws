// 参数读取与模式常量判定。1:1 对应 mode_manager.py 的 __init__ 前半段。
#include "cerberus_task_cpp/mode_params.hpp"

#include <algorithm>

namespace cerberus_task_cpp
{
namespace
{
std::string s(rclcpp::Node & n, const char * name, const char * def)
{
  return n.declare_parameter<std::string>(name, std::string(def));
}
double d(rclcpp::Node & n, const char * name, double def)
{
  return n.declare_parameter<double>(name, def);
}
bool b(rclcpp::Node & n, const char * name, bool def)
{
  return n.declare_parameter<bool>(name, def);
}
std::vector<std::string> v(
  rclcpp::Node & n, const char * name, std::vector<std::string> def)
{
  return n.declare_parameter<std::vector<std::string>>(name, def);
}
}  // namespace

bool is_valid_mode(const std::string & mode)
{
  return mode == kIdle || mode == kFollow || mode == kWaypoint ||
         mode == kEstop || mode == kTeleop;
}

bool is_nav_mode(const std::string & mode)
{
  return mode == kFollow || mode == kWaypoint;
}

ModeParams load_mode_params(rclcpp::Node & n)
{
  ModeParams p;

  p.initial_mode = s(n, "initial_mode", kIdle);

  // 每个模式对应哪个源话题。想换源只改这里，不用改代码。
  p.source_follow = s(n, "source_follow", "cmd_vel");
  p.source_waypoint = s(n, "source_waypoint", "cmd_vel");
  // 远程人工接管的源。必须与 cerberus_monitor 的 teleop_topic 一致，
  // system.launch.py 里两边默认都是 cmd_vel_teleop。
  p.source_teleop = s(n, "source_teleop", "cmd_vel_teleop");
  // 最终输出，chassis_driver 的 cmd_vel 要 remap 到这个名字
  p.output_topic = s(n, "output_topic", "cmd_vel_mux");
  // 离开移动模式时广播的导航撤销通知（std_msgs/String，内容为原因）。
  // 本节点只订阅速度、不持有 Nav2 goal handle，无法直接 cancel；
  // 由 follow_person / remote_bridge 订阅后各自撤销持有的目标，
  // 避免模式已经切走、Nav2 行为树还在执行旧目标。
  p.cancel_topic = s(n, "cancel_topic", "/cerberus/nav/cancel");

  // 20Hz：Nav2 velocity_smoother 以 10Hz 输出，仲裁器保持最新速度
  p.control_rate = d(n, "control_rate", 20.0);
  // 源心跳超时。跟随节点 20Hz 发、Nav2 10Hz 发，0.4s 相当于漏 4~8 帧
  // 才判定断线 —— 既不会被偶发卡顿误伤，又能在真断线时半秒内停下
  p.source_timeout = d(n, "source_timeout", 0.4);
  // 切模式后静默多久，用来排空旧模式还在管道里的那几帧。
  // 0.25 -> 0.5：取消目标到 Nav2 停止出速度之间的往返（action 取消 +
  // controller 收尾）实测可到 0.3~0.4s，0.25s 会漏掉尾速。
  p.switch_blank = d(n, "switch_blank", 0.5);
  // 兜底限幅，必须 >= 各模式自己的限幅，否则会把正常的指令削掉
  p.max_linear = d(n, "max_linear", 0.50);
  p.max_linear_reverse = d(n, "max_linear_reverse", 0.10);
  p.max_angular = d(n, "max_angular", 0.80);

  // 切模式顺手切视觉白名单，省 NPU。设 false 则完全不碰视觉节点。
  p.auto_vision = b(n, "auto_vision", true);
  // idle/estop 时是否关掉视觉。关掉能让整套视觉（取流+推理）停下来，
  // 但重新开会有 1~2s 空窗，教学演示时若频繁切换可设 false
  p.vision_off_when_idle = b(n, "vision_off_when_idle", true);
  // 各模式的默认类别白名单。不写某模式 = 不改白名单（保持全类别）
  p.classes_follow = v(n, "classes_follow", {"person"});
  p.classes_waypoint = v(n, "classes_waypoint", {"person", "car"});
  // teleop 默认不改白名单（空列表 = 保持当前），人工开的时候视觉
  // 继续给操作员看着，关掉反而更危险。
  p.classes_teleop = v(n, "classes_teleop", {kKeepClasses});

  std::transform(
    p.initial_mode.begin(), p.initial_mode.end(), p.initial_mode.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});

  return p;
}

}  // namespace cerberus_task_cpp