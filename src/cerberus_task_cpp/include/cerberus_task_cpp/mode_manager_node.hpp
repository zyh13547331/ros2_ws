// 模式仲裁器：把当前模式的 cmd_vel 源转发到 cmd_vel_mux。
//
// 本体只做「选源 -> 限幅 -> 发布」和模式切换的副作用（静默窗口、
// 导航撤销广播、视觉联动）。源表、限幅、视觉联动各有自己的文件。
#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <cerberus_msgs/msg/task_command.hpp>
#include <cerberus_msgs/msg/task_status.hpp>
#include <cerberus_msgs/srv/set_mode.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "cerberus_task_cpp/mode_params.hpp"
#include "cerberus_task_cpp/source_table.hpp"
#include "cerberus_task_cpp/vision_link.hpp"

namespace cerberus_task_cpp
{
class ModeManagerNode : public rclcpp::Node
{
public:
  explicit ModeManagerNode(const rclcpp::NodeOptions & options);
  ~ModeManagerNode() override;

  // 退出前把底盘松开：Ctrl-C 后没人再发 cmd_vel，底盘自己的看门狗也会停，
  // 但显式发一帧 0 更稳妥（看门狗可能被设成 0 关掉了）。
  void shutdown_publish_zero();

  const std::string & mode() const {return mode_;}

private:
  // ---- 输入 ----
  void on_source(const std::string & src, const geometry_msgs::msg::Twist & msg);
  void on_command(const cerberus_msgs::msg::TaskCommand & msg);

  // ---- 输出 ----
  void tick();
  void publish_state();
  void starve_warn(const std::string & src, const std::string & reason);

  // ---- 模式切换 ----
  bool switch_mode(const std::string & mode);
  void on_set_mode(
    const std::shared_ptr<cerberus_msgs::srv::SetMode::Request> req,
    std::shared_ptr<cerberus_msgs::srv::SetMode::Response> res);
  void on_get_mode(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);

  static double mono_s();

  // ---- 配置 ----
  ModeParams params_;
  ClampLimits limits_;
  SourceTable sources_;

  // ---- 状态 ----
  std::string mode_;
  // src -> (单调时刻, Twist)。每个源只留最新一帧，旧帧没有价值：
  // 转发的是「当前指令」，不是历史。
  struct RxEntry
  {
    double stamp = 0.0;
    Twist twist;
    bool valid = false;
  };
  std::map<std::string, RxEntry> rx_;
  // 记录每个源最近一次「非激活却还在发速度」的告警时刻，用来节流
  std::map<std::string, double> warned_at_;
  // 各源累计被丢弃的帧数，切换模式时打印，便于确认「互斥真的生效了」
  std::map<std::string, int> dropped_;

  double blank_until_ = 0.0;
  double mode_since_ = 0.0;
  // 源断线告警的状态位：只在翻转时打日志，避免 20Hz 刷屏
  bool rx_starved_ = false;

  // ---- ROS 接口 ----
  rclcpp::Publisher<Twist>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cancel_pub_;
  rclcpp::Publisher<cerberus_msgs::msg::TaskStatus>::SharedPtr status_pub_;

  // 订阅 handle 必须保留：rclcpp 的 Node 只持 weak_ptr，
  // 局部变量一析构订阅就没了（表现为「话题在但收不到」）。
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  std::vector<rclcpp::ServiceBase::SharedPtr> srvs_;

  std::unique_ptr<VisionLink> vision_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::TimerBase::SharedPtr state_timer_;
};

}  // namespace cerberus_task_cpp