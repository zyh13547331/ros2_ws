// 模式仲裁器本体。1:1 移植自 mode_manager.py。
#include "cerberus_task_cpp/mode_manager_node.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace cerberus_task_cpp
{
ModeManagerNode::ModeManagerNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("mode_manager", options)
{
  params_ = load_mode_params(*this);

  limits_.max_linear = params_.max_linear;
  limits_.max_linear_reverse = params_.max_linear_reverse;
  limits_.max_angular = params_.max_angular;

  sources_ = SourceTable(
    params_.source_follow, params_.source_waypoint, params_.source_teleop);

  for (const auto & t : sources_.unique_topics()) {
    dropped_[t] = 0;
  }

  pub_ = create_publisher<Twist>(params_.output_topic, 10);
  state_pub_ = create_publisher<std_msgs::msg::String>(
    "/cerberus/mode/state", 10);
  cancel_pub_ = create_publisher<std_msgs::msg::String>(
    params_.cancel_topic, 10);
  status_pub_ = create_publisher<cerberus_msgs::msg::TaskStatus>(
    "/cerberus/task/status", 10);

  // 每个源都订阅上（哪怕当前不用）：动态增删订阅者会带来发现延迟，
  // 切模式的瞬间正好是最需要指令连贯的时候。
  for (const auto & src : sources_.unique_topics()) {
    subs_.push_back(create_subscription<Twist>(
      src, 10,
      [this, src](const Twist::SharedPtr msg) {on_source(src, *msg);}));
  }

  srvs_.push_back(create_service<cerberus_msgs::srv::SetMode>(
    "/cerberus/mode/set_mode",
    [this](
      const std::shared_ptr<cerberus_msgs::srv::SetMode::Request> req,
      std::shared_ptr<cerberus_msgs::srv::SetMode::Response> res) {
      on_set_mode(req, res);
    }));
  srvs_.push_back(create_service<std_srvs::srv::Trigger>(
    "/cerberus/mode/get_mode",
    [this](
      const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
      on_get_mode(req, res);
    }));

  vision_ = std::make_unique<VisionLink>(this, params_);

  // 外部下发的任务指令只做转发 + 记录，具体含义由各模式节点解释
  subs_.push_back(create_subscription<cerberus_msgs::msg::TaskCommand>(
    "/cerberus/task/command", 10,
    [this](const cerberus_msgs::msg::TaskCommand::SharedPtr msg) {
      on_command(*msg);
    }));

  tick_timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / std::max(params_.control_rate, 1.0)),
    [this]() {tick();});
  // 状态心跳 1Hz：外部（UI/监控）靠它判断模式管理器还活着，
  // 而不是靠「还能不能切模式」
  state_timer_ = create_wall_timer(
    std::chrono::seconds(1), [this]() {publish_state();});

  mode_ = params_.initial_mode;
  if (!is_valid_mode(mode_)) {
    RCLCPP_WARN(
      get_logger(),
      "initial_mode=%s 非法，按 idle 启动；可选 idle/follow/waypoint/estop/teleop",
      mode_.c_str());
    mode_ = kIdle;
  }
  mode_since_ = mono_s();

  std::string srcs;
  for (const auto & t : sources_.unique_topics()) {
    srcs += t + " ";
  }
  RCLCPP_INFO(
    get_logger(), "模式仲裁器已启动：mode=%s，输出 -> %s，源 %s",
    mode_.c_str(), params_.output_topic.c_str(), srcs.c_str());
  publish_state();
}

ModeManagerNode::~ModeManagerNode()
{
  // 视觉客户端在 VisionLink 里，随 unique_ptr 释放；这里只确保订阅/服务
  // 的 handle 在 node 基类析构前释放干净。
  subs_.clear();
  srvs_.clear();
}

double ModeManagerNode::mono_s()
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

void ModeManagerNode::shutdown_publish_zero()
{
  if (rclcpp::ok() && pub_) {
    pub_->publish(Twist());
  }
}

// ---------- 输入 ----------

void ModeManagerNode::on_source(
  const std::string & src, const Twist & msg)
{
  const double now = mono_s();
  const std::string active_src = sources_.topic_for(mode_);
  if (src != active_src) {
    dropped_[src] = dropped_.count(src) ? dropped_[src] + 1 : 1;
    // 非激活源还在发速度 = 有节点没听到模式切换，是真正的 bug，
    // 必须让人看见；但按 5s 节流，否则 20Hz 会把日志洗掉
    const double last = warned_at_.count(src) ? warned_at_[src] : 0.0;
    if (is_moving(msg) && now - last > 5.0) {
      warned_at_[src] = now;
      RCLCPP_WARN(
        get_logger(),
        "%s 在非激活状态下输出速度（当前模式 %s），已丢弃。"
        "如果是刚切模式，属于排空期，可忽略",
        SourceTable::label(src).c_str(), mode_.c_str());
    }
    return;
  }
  auto & e = rx_[src];
  e.stamp = now;
  e.twist = msg;
  e.valid = true;
}

void ModeManagerNode::on_command(const cerberus_msgs::msg::TaskCommand & msg)
{
  // 任务指令透传：记一条日志，然后按 header.frame_id 里的模式名核对。
  //
  // 本节点不解释 command_type，那是各模式节点的事。这里只做广播，
  // 让「外部 APP -> 任务层 -> 模式节点」这条链路先通起来。
  RCLCPP_INFO(
    get_logger(),
    "收到任务指令 task_id='%s' type='%s' target='%s' payload='%s'",
    msg.task_id.c_str(), msg.command_type.c_str(),
    msg.target_location.c_str(), msg.payload.c_str());
  if (!msg.header.frame_id.empty() && msg.header.frame_id != mode_) {
    RCLCPP_WARN(
      get_logger(),
      "任务指令的 header.frame_id='%s' 与当前模式 %s 不一致，已忽略",
      msg.header.frame_id.c_str(), mode_.c_str());
  }
}

// ---------- 输出 ----------

void ModeManagerNode::tick()
{
  // 20Hz：选源 -> 限幅 -> 发布。所有安全判断都收敛在这一个函数里。
  Twist out;               // 默认全 0，任何异常分支都发它
  const double now = mono_s();

  if (mode_ == kIdle || mode_ == kEstop) {
    // 全 0
  } else if (now < blank_until_) {
    // 切模式后的静默窗口
  } else {
    const std::string src = sources_.topic_for(mode_);
    const auto it = rx_.find(src);
    if (it == rx_.end() || !it->second.valid) {
      starve_warn(src, "还没收到过任何速度指令");
    } else {
      const double age = now - it->second.stamp;
      if (age > params_.source_timeout) {
        char buf[96];
        std::snprintf(
          buf, sizeof(buf), "已 %.2fs 没更新（超时 %.2fs）",
          age, params_.source_timeout);
        starve_warn(src, buf);
      } else {
        rx_starved_ = false;
        out = clamp_twist(it->second.twist, limits_);
      }
    }
  }

  pub_->publish(out);
}

void ModeManagerNode::starve_warn(
  const std::string & src, const std::string & reason)
{
  // 源断线告警。只在状态翻转时打，避免 20Hz 刷屏。
  if (rx_starved_) {
    return;
  }
  rx_starved_ = true;
  RCLCPP_WARN(
    get_logger(), "模式 %s 的速度源 %s 断线：%s，底盘已停车",
    mode_.c_str(), src.c_str(), reason.c_str());
}

void ModeManagerNode::publish_state()
{
  // 广播当前模式。1Hz 心跳 + 每次切换各发一次。
  std_msgs::msg::String msg;
  msg.data = mode_;
  state_pub_->publish(msg);
}

// ---------- 模式切换 ----------

bool ModeManagerNode::switch_mode(const std::string & mode)
{
  const std::string old = mode_;
  if (old == mode) {
    return false;
  }

  // 汇总本次被丢弃的帧数（仅在日志里用）
  std::string dropped_text;
  for (const auto & kv : dropped_) {
    if (kv.second > 0) {
      if (!dropped_text.empty()) {
        dropped_text += ", ";
      }
      dropped_text += SourceTable::label(kv.first) + ": " +
        std::to_string(kv.second);
    }
  }

  mode_ = mode;
  mode_since_ = mono_s();
  // 先发一帧 0 再静默：旧模式最后那几帧速度不能带进新模式
  pub_->publish(Twist());
  blank_until_ = mode_since_ + params_.switch_blank;
  rx_.clear();
  rx_starved_ = false;
  for (auto & kv : dropped_) {
    kv.second = 0;
  }

  if (dropped_text.empty()) {
    RCLCPP_INFO(
      get_logger(), "模式切换 %s -> %s", old.c_str(), mode_.c_str());
  } else {
    RCLCPP_INFO(
      get_logger(), "模式切换 %s -> %s；本次 %s 期间丢弃了 {%s}",
      old.c_str(), mode_.c_str(), old.c_str(), dropped_text.c_str());
  }
  publish_state();

  // 离开会向 Nav2 派发目标的模式时，通知目标持有人撤销。
  // 不撤销的话，waypoint -> idle 之后 bt_navigator 仍会按旧目标出速度，
  // 下次切回来还会接着跑一条已经过期的路径。
  if (is_nav_mode(old)) {
    std_msgs::msg::String note;
    note.data = "mode " + old + " -> " + mode;
    cancel_pub_->publish(note);
    RCLCPP_INFO(
      get_logger(), "已广播导航撤销 %s（%s -> %s）",
      params_.cancel_topic.c_str(), old.c_str(), mode_.c_str());
  }

  // 切到一个「源上根本没人在发」的模式是最常见的困惑来源，
  // 尤其是启动任务层时 Nav2 没启动：此时仲裁器会一直发 0（这是对的，
  // 安全），但日志只有一条「源断线」，看不出根因。所以这里直接点名。
  const std::string src = sources_.topic_for(mode);
  if (!src.empty() && count_publishers(src) == 0) {
    RCLCPP_WARN(
      get_logger(),
      "模式 %s 的速度源 %s 上没有任何发布者。"
      "车辆会保持静止（仲裁器会一直发 0 速度）。"
      "移动模式需要 Nav2 提供规划速度，请先启动定位与 Nav2",
      mode.c_str(), src.c_str());
  }
  return true;
}

void ModeManagerNode::on_set_mode(
  const std::shared_ptr<cerberus_msgs::srv::SetMode::Request> req,
  std::shared_ptr<cerberus_msgs::srv::SetMode::Response> res)
{
  std::string mode = req->mode;
  std::transform(
    mode.begin(), mode.end(), mode.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  // 去掉首尾空白：服务调用方常从命令行手敲，带空格很常见
  const auto b = mode.find_first_not_of(" \t\r\n");
  const auto e = mode.find_last_not_of(" \t\r\n");
  mode = (b == std::string::npos) ? std::string() : mode.substr(b, e - b + 1);

  if (!is_valid_mode(mode)) {
    res->success = false;
    res->message = "未知模式 '" + mode +
      "'，可选：idle/follow/waypoint/estop/teleop";
    return;
  }

  const bool changed = switch_mode(mode);

  // 视觉联动是「顺手做的事」，它出错绝不能把模式服务搞挂：
  // Python 版这里抛异常直接杀掉节点，一次 vision 参数异常就会连带丢掉
  // 整个仲裁器（现场表现是切 teleop 后车彻底不动）。C++ 用 try 兜住。
  std::string note;
  try {
    note = vision_->apply(mode, req->enable_classes);
  } catch (const std::exception & exc) {
    RCLCPP_ERROR(get_logger(), "视觉联动失败（已忽略）：%s", exc.what());
    note = std::string("视觉联动失败：") + exc.what();
  }

  res->success = true;
  res->message = changed ? ("已切到 " + mode) : ("当前已是 " + mode);
  if (!note.empty()) {
    res->message += "；" + note;
  }
}

void ModeManagerNode::on_get_mode(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  const double hold = mono_s() - mode_since_;
  char buf[64];
  std::snprintf(buf, sizeof(buf), "（已保持 %.1fs）", hold);
  res->success = true;
  res->message = mode_ + buf;
}

}  // namespace cerberus_task_cpp