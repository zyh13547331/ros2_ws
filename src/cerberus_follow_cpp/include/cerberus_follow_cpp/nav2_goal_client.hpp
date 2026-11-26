// Nav2 目标点的生命周期管理，单独一个类。
//
// 为什么值得拆：这段是原文件里最容易踩坑的地方 —— 回调竞态、抢占重发、
// cancel 往返、stamp 腐烂，四个问题交织在一起，混在 _tick 里根本没法
// 单独想清楚。现在它是自成一体的状态机：只有「当前想要哪个目标」
// 这一个输入，和「该不该重发」这一个输出。
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include <action_msgs/srv/cancel_goal.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

namespace cerberus_follow_cpp
{
struct Nav2GoalConfig
{
  double goal_update_distance = 0.40;
  double goal_update_interval = 1.0;
  double goal_retry_interval = 2.0;
  double follow_distance = 1.0;
  double goal_min_advance = 0.45;
  std::string global_frame;
};

using NavigateToPose = nav2_msgs::action::NavigateToPose;

class Nav2GoalClient
{
public:
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  // 停车回调：cancel(stop=true) 时要用它发一条零速，
  // 否则车会带着最后的 Nav2 速度继续走。
  using StopCallback = std::function<void()>;

  Nav2GoalClient(
    rclcpp::Node * node, const std::string & action_name,
    const Nav2GoalConfig & cfg, StopCallback stop_cb);

  bool server_ready() const;

  // 模式切换时同步 active 标志（非 active 时不再发新目标）。
  void set_active(bool active) {active_ = active;}
  bool active() const {return active_;}

  // 每个控制周期调用：决定是重发、抢占还是什么都不做。
  void request(double robot_x, double robot_y, double target_x, double target_y);

  // 撤销当前目标。stop=true 时先发零速。
  //
  // stop=false 用于「取消目标后马上要转去找人」的场景：
  // 零速会把 last_w 归零，而 slew 每帧最多只能加快
  // max_angular_accel*dt，于是搜索旋转的角速度会被永久压在
  // 3.0*0.05 = 0.15rad/s（设计值 0.35 只跑出 43%），20s 只转 172°，
  // 连半圈都不到 —— 人站在车后侧就永远找不到。
  void cancel(bool stop);

  bool has_goal() const {return goal_handle_ != nullptr;}
  bool canceling() const {return canceling_;}

private:
  void send_desired_goal();
  void on_goal_response(const GoalHandle::SharedPtr & handle);
  void on_goal_result(const GoalHandle::WrappedResult & result);
  void cancel_current_goal();
  void on_cancel_response(
    const action_msgs::srv::CancelGoal::Response::SharedPtr & response);

  rclcpp::Node * node_ = nullptr;
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  Nav2GoalConfig cfg_;
  StopCallback stop_cb_;
  rclcpp::Logger logger_;

  bool active_ = false;
  bool canceling_ = false;
  bool cancel_on_accept_ = false;
  // 已经发出请求但响应还没回来。语义等同 Python 版的
  // `_goal_response_future is not None`（防止同一时刻有两次在途的 send），
  // 只是 rclcpp_action 用回调而不是 future。
  bool response_pending_ = false;

  bool has_desired_ = false;
  geometry_msgs::msg::PoseStamped desired_goal_;

  GoalHandle::SharedPtr goal_handle_;
  // 用 goal id 而不是裸指针判断「回调是不是当前这个目标」。
  std::array<uint8_t, 16> goal_id_{};
  bool has_goal_id_ = false;

  bool has_sent_xy_ = false;
  double sent_x_ = 0.0;
  double sent_y_ = 0.0;

  bool has_request_xy_ = false;
  double request_x_ = 0.0;
  double request_y_ = 0.0;

  double goal_request_at_ = -1e9;
  double goal_sent_at_ = -1e9;
};

}  // namespace cerberus_follow_cpp