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
  ExploreParams params_;

  // ---- 状态 ----
  Grid grid_;
  bool has_map_ = false;
  double map_mono_ = 0.0;
  std::string mode_ = "idle";
  bool goal_active_ = false;
  bool cancel_requested_ = false;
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
