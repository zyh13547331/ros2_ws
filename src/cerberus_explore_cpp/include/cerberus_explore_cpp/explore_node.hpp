// frontier 探索节点。
//
// 只发 NavigateToPose，绝不发 cmd_vel：速度出口仍然是 mode_manager，
// 它那边的 source_timeout 是最后一道停车保险。
#pragma once

#include <chrono>
#include <memory>
#include <string>

#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "cerberus_explore_cpp/blacklist.hpp"
#include "cerberus_explore_cpp/frontier.hpp"
#include "cerberus_explore_cpp/grid.hpp"

namespace cerberus_explore_cpp
{

class ExploreNode : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  ExploreNode();

private:
  void onMap(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr & msg);
  void onMode(const std_msgs::msg::String::ConstSharedPtr & msg);
  void onCancel(const std_msgs::msg::String::ConstSharedPtr & msg);
  void onResult(const GoalHandle::WrappedResult & result);
  void tick();

  bool robotPose(double & x, double & y);
  int startCell(double robot_x, double robot_y) const;
  void sendGoal(const GoalChoice & goal);
  void cancelActive(const std::string & why);
  void blacklistActive(const std::string & why);
  void publishState(const std::string & state, std::size_t clusters);

  static double monoSeconds();

  // ---- 参数 ----
  std::string map_frame_ = "map";
  std::string base_frame_ = "base_footprint";
  std::string require_mode_ = "waypoint";
  double map_timeout_ = 3.0;
  double goal_timeout_ = 120.0;
  double no_progress_timeout_ = 30.0;
  double progress_epsilon_ = 0.10;
  double blacklist_radius_ = 0.8;
  double blacklist_ttl_ = 180.0;
  double goal_abort_radius_ = 0.45;
  int finish_confirm_cycles_ = 5;
  double ready_min_free_m2_ = 1.0;
  double ready_min_cycles_ = 15.0;
  // 允许宣布「探索完成」所需的最小已知面积。车静止时 SLAM 不长图，
  // 几平米就报完成是假阳性（实测 3.1 m² 就报了，而雷达右侧有 4.3 m 空间）。
  double finish_min_known_m2_ = 12.0;
  ExploreParams params_;

  // ---- 状态 ----
  Grid grid_;
  bool has_map_ = false;
  double map_mono_ = 0.0;
  std::string mode_ = "idle";
  bool goal_active_ = false;
  bool cancel_requested_ = false;
  // 【CT-7】accept 前取消：响应返回后立刻撤销，不让 Nav2 遗留目标继续驱动车
  bool cancel_on_accept_ = false;
  bool has_goal_id_ = false;
  rclcpp_action::GoalUUID goal_id_{};
  bool finished_ = false;
  GoalChoice goal_;
  double goal_sent_mono_ = 0.0;
  double goal_best_dist_ = 0.0;
  double last_progress_mono_ = 0.0;
  double robot_x_ = 0.0;
  double robot_y_ = 0.0;
  int no_candidate_cycles_ = 0;
  std::size_t last_clusters_ = 0;
  double started_mono_ = 0.0;
  // 建图刚启动时 /map 会先发一帧"尺寸接近 0"或"全是 unknown"的图，
  // 这时它确实没有 frontier。若把这种帧也计入无候选轮次，探索会在
  // 8 秒内自己宣告完成（实测：tick=1s x finish_confirm_cycles=5）。
  // 所以要求地图先"真的建立起来"（已知格子面积够大）才开始计数。
  bool map_ready_ = false;
  double map_ready_mono_ = 0.0;
  // Nav2 拒绝目标的连续次数。action_server_is_ready() 只说明"动作服务器
  // 存在"，不代表 lifecycle 已经 activate 完（实测 bt_navigator 比探索节点
  // 晚 2.5s 才连上 bond，这期间 accept 会直接回 false）。
  // 这种拒绝不是"这个边界探不了"，不能拉黑，否则一次启动时序抖动
  // 就把所有可行目标拉黑，探索立刻自我结束。
  int reject_streak_ = 0;
  double next_goal_mono_ = 0.0;   // 下一个目标最早何时可发
  Blacklist blacklist_;
  GoalHandle::SharedPtr goal_handle_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cancel_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr goal_client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cerberus_explore_cpp
