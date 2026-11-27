#include "cerberus_explore_cpp/explore_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>

#include <tf2/exceptions.h>
#include <tf2/time.h>

namespace cerberus_explore_cpp
{

ExploreNode::ExploreNode()
: rclcpp::Node("explore_node")
{
  map_frame_ = declare_parameter<std::string>("map_frame", "map");
  base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
  require_mode_ = declare_parameter<std::string>("require_mode", "waypoint");
  const double tick_period = std::max(
    0.1, declare_parameter<double>("tick_period", 1.0));
  map_timeout_ = declare_parameter<double>("map_timeout", 3.0);
  goal_timeout_ = declare_parameter<double>("goal_timeout", 120.0);
  no_progress_timeout_ = declare_parameter<double>("no_progress_timeout", 30.0);
  progress_epsilon_ = declare_parameter<double>("progress_epsilon", 0.10);
  blacklist_radius_ = declare_parameter<double>("blacklist_radius", 0.8);
  blacklist_ttl_ = declare_parameter<double>("blacklist_ttl", 180.0);
  goal_abort_radius_ = declare_parameter<double>("goal_abort_radius", 0.45);
  finish_confirm_cycles_ = std::max(
    1, static_cast<int>(declare_parameter<int>("finish_confirm_cycles", 5)));
  params_.min_frontier_cells = std::max(
    1, static_cast<int>(declare_parameter<int>("min_frontier_cells", 10)));
  params_.min_goal_distance = declare_parameter<double>("min_goal_distance", 0.5);
  params_.max_goal_distance = declare_parameter<double>("max_goal_distance", 8.0);
  params_.goal_clearance = declare_parameter<double>("goal_clearance", 0.20);
  params_.switch_hysteresis = declare_parameter<double>("switch_hysteresis", 0.20);
  const std::string map_topic = declare_parameter<std::string>("map_topic", "map");
  const std::string action_name =
    declare_parameter<std::string>("action_name", "navigate_to_pose");

  started_mono_ = monoSeconds();

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // slam_toolbox 的 /map 是 latched（transient_local）。用默认 volatile QoS
  // 订阅会一直收不到那一帧，表现就是探索节点"有图却不动"。
  const auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    map_topic, map_qos,
    [this](const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {onMap(msg);});
  mode_sub_ = create_subscription<std_msgs::msg::String>(
    "/cerberus/mode/state", 10,
    [this](const std_msgs::msg::String::ConstSharedPtr msg) {onMode(msg);});
  cancel_sub_ = create_subscription<std_msgs::msg::String>(
    "/cerberus/nav/cancel", 10,
    [this](const std_msgs::msg::String::ConstSharedPtr msg) {onCancel(msg);});
  state_pub_ = create_publisher<std_msgs::msg::String>(
    "/cerberus/explore/state", 10);
  goal_client_ = rclcpp_action::create_client<NavigateToPose>(this, action_name);
  timer_ = create_wall_timer(
    std::chrono::duration<double>(tick_period), [this]() {tick();});

  RCLCPP_INFO(
    get_logger(),
    "frontier 探索已启动：动作 %s，要求模式 %s，目标范围 %.1f~%.1f m，"
    "黑名单 %.1f m/%.0f s",
    action_name.c_str(), require_mode_.c_str(), params_.min_goal_distance,
    params_.max_goal_distance, blacklist_radius_, blacklist_ttl_);
}

double ExploreNode::monoSeconds()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

void ExploreNode::onMap(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr & msg)
{
  Grid grid = makeGrid(*msg);
  if (!grid.valid()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "/map 尺寸与 data 不一致（%u x %u），已忽略这一帧",
      msg->info.width, msg->info.height);
    return;
  }
  grid_ = std::move(grid);
  has_map_ = true;
  map_mono_ = monoSeconds();
}

void ExploreNode::onMode(const std_msgs::msg::String::ConstSharedPtr & msg)
{
  mode_ = msg->data;
}

void ExploreNode::onCancel(const std_msgs::msg::String::ConstSharedPtr & msg)
{
  cancelActive("mode_manager 撤销：" + msg->data);
}

bool ExploreNode::robotPose(double & x, double & y)
{
  try {
    // 0.2s 超时：探索节点晚于整机栈起来，TF 监听器刚建时 buffer 里还没凑齐
    // map->odom->base 这条链，不等一下会报一次 "extrapolation into the past"
    // （只影响启动第一帧，但日志里看着像故障）。
    const auto tf = tf_buffer_->lookupTransform(
      map_frame_, base_frame_, tf2::TimePointZero, tf2::durationFromSec(0.2));
    x = tf.transform.translation.x;
    y = tf.transform.translation.y;
    return true;
  } catch (const tf2::TransformException & exc) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "等待 TF %s -> %s：%s", map_frame_.c_str(), base_frame_.c_str(),
      exc.what());
    return false;
  }
}

int ExploreNode::startCell(double robot_x, double robot_y) const
{
  int cx = 0;
  int cy = 0;
  if (grid_.worldToCell(robot_x, robot_y, cx, cy) && grid_.isFree(cx, cy)) {
    return grid_.index(cx, cy);
  }
  // 地图滞后或机器人正被障碍占住时，退到 0.30 m 内最近的自由格。
  return nearestFreeCell(grid_, robot_x, robot_y, 0.30);
}

void ExploreNode::tick()
{
  const double now = monoSeconds();

  if (!has_map_ || (now - map_mono_) > map_timeout_) {
    if (goal_active_) {
      cancelActive("地图超时");
    }
    publishState(has_map_ ? "stale_map" : "wait_map", 0);
    return;
  }
  if (finished_) {
    publishState("finished", last_clusters_);
    return;
  }

  double robot_x = 0.0;
  double robot_y = 0.0;
  if (!robotPose(robot_x, robot_y)) {
    publishState("no_tf", 0);
    return;
  }
  robot_x_ = robot_x;
  robot_y_ = robot_y;

  // 只在 waypoint 模式下发目标。其它模式下 Nav2 出的速度会被 mode_manager
  // 当成"非激活源"丢掉，车不动 -> 无进展 -> 把所有边界拉黑，一次误操作
  // 就把整次探索废掉。
  if (!require_mode_.empty() && mode_ != require_mode_) {
    if (goal_active_) {
      cancelActive("模式切到 " + mode_);
    }
    publishState("paused_mode", 0);
    return;
  }

  if (!goal_client_->action_server_is_ready()) {
    publishState("wait_nav", 0);
    return;
  }

  const auto mask = frontierMask(grid_);
  const int start = startCell(robot_x, robot_y);
  if (start < 0) {
    publishState("robot_off_map", 0);
    return;
  }
  const auto dist = geodesicDistance(grid_, start);
  const auto clusters = findClusters(grid_, mask, dist, params_.min_frontier_cells);
  last_clusters_ = clusters.size();
  blacklist_.prune(now);

  if (goal_active_) {
    const double remaining = std::hypot(goal_.x - robot_x, goal_.y - robot_y);
    if (remaining < goal_best_dist_ - progress_epsilon_) {
      goal_best_dist_ = remaining;
      last_progress_mono_ = now;
    }
    if (now - goal_sent_mono_ > goal_timeout_) {
      blacklistActive("目标超时");
    } else if (now - last_progress_mono_ > no_progress_timeout_) {
      blacklistActive("长时间无进展");
    } else if (!frontierNear(grid_, mask, goal_.x, goal_.y, goal_abort_radius_)) {
      cancelActive("该处边界已被探掉");
    }
    if (goal_active_) {
      publishState("exploring", clusters.size());
      return;
    }
  }

  const GoalChoice goal = selectGoal(
    grid_, clusters, params_, robot_x, robot_y, blacklist_, now);
  if (goal.valid) {
    no_candidate_cycles_ = 0;
    sendGoal(goal);
    publishState("goal_sent", clusters.size());
    return;
  }

  if (++no_candidate_cycles_ >= finish_confirm_cycles_) {
    finished_ = true;
    publishState("finished", clusters.size());
    RCLCPP_INFO(
      get_logger(),
      "探索完成：连续 %d 轮没有可用边界（累计 %.0f s）。"
      "地图未自动保存，请用网页「保存地图」或 save_map.py",
      no_candidate_cycles_, now - started_mono_);
    return;
  }
  publishState("no_frontier", clusters.size());
}

void ExploreNode::sendGoal(const GoalChoice & goal)
{
  NavigateToPose::Goal msg;
  msg.pose.header.frame_id = map_frame_;
  msg.pose.header.stamp = now();
  msg.pose.pose.position.x = goal.x;
  msg.pose.pose.position.y = goal.y;
  msg.pose.pose.orientation.z = std::sin(goal.yaw * 0.5);
  msg.pose.pose.orientation.w = std::cos(goal.yaw * 0.5);

  const double gx = goal.x;
  const double gy = goal.y;

  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  options.goal_response_callback =
    [this, gx, gy](const GoalHandle::SharedPtr & handle) {
      if (!handle) {
        RCLCPP_WARN(get_logger(), "目标 (%.2f, %.2f) 被 Nav2 拒绝，拉黑", gx, gy);
        blacklist_.add(
          gx, gy, blacklist_radius_, blacklist_ttl_, monoSeconds());
        goal_active_ = false;
        goal_handle_.reset();
        return;
      }
      goal_handle_ = handle;
    };
  options.result_callback =
    [this](const GoalHandle::WrappedResult & result) {onResult(result);};

  goal_ = goal;
  goal_active_ = true;
  cancel_requested_ = false;
  goal_sent_mono_ = monoSeconds();
  last_progress_mono_ = goal_sent_mono_;
  goal_best_dist_ = std::hypot(goal.x - robot_x_, goal.y - robot_y_);
  goal_client_->async_send_goal(msg, options);

  RCLCPP_INFO(
    get_logger(), "新目标 (%.2f, %.2f) 测地距离 %.1f m，剩余边界簇 %zu，黑名单 %zu 项",
    goal.x, goal.y, goal.distance, last_clusters_, blacklist_.size());
}

void ExploreNode::cancelActive(const std::string & why)
{
  if (!goal_active_) {
    return;
  }
  RCLCPP_INFO(get_logger(), "撤销目标 (%.2f, %.2f)：%s", goal_.x, goal_.y, why.c_str());
  cancel_requested_ = true;
  if (goal_handle_) {
    goal_client_->async_cancel_goal(goal_handle_);
  }
  goal_active_ = false;
  goal_handle_.reset();
}

void ExploreNode::blacklistActive(const std::string & why)
{
  if (!goal_active_) {
    return;
  }
  RCLCPP_WARN(
    get_logger(), "放弃目标 (%.2f, %.2f)：%s；周围 %.1f m 内 %.0f s 不再尝试",
    goal_.x, goal_.y, why.c_str(), blacklist_radius_, blacklist_ttl_);
  blacklist_.add(goal_.x, goal_.y, blacklist_radius_, blacklist_ttl_, monoSeconds());
  cancelActive(why);
}

void ExploreNode::onResult(const GoalHandle::WrappedResult & result)
{
  const bool cancelled_by_us = cancel_requested_;
  cancel_requested_ = false;
  goal_active_ = false;
  goal_handle_.reset();
  if (cancelled_by_us) {
    return;                       // 我们自己撤销的，不算失败
  }
  if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
    RCLCPP_INFO(get_logger(), "目标 (%.2f, %.2f) 已到达", goal_.x, goal_.y);
    return;
  }
  RCLCPP_WARN(
    get_logger(), "目标 (%.2f, %.2f) 失败（code=%d），拉黑 %.1f m / %.0f s",
    goal_.x, goal_.y, static_cast<int>(result.code), blacklist_radius_,
    blacklist_ttl_);
  blacklist_.add(goal_.x, goal_.y, blacklist_radius_, blacklist_ttl_, monoSeconds());
}

void ExploreNode::publishState(const std::string & state, std::size_t clusters)
{
  char buf[320];
  std::snprintf(
    buf, sizeof(buf),
    "{\"state\":\"%s\",\"clusters\":%zu,\"goal\":%s,\"goal_x\":%.2f,"
    "\"goal_y\":%.2f,\"dist\":%.2f,\"blacklist\":%zu,\"elapsed\":%.1f}",
    state.c_str(), clusters, goal_active_ ? "true" : "false",
    goal_.x, goal_.y, goal_.distance, blacklist_.size(),
    monoSeconds() - started_mono_);
  std_msgs::msg::String msg;
  msg.data = buf;
  state_pub_->publish(msg);
}

}  // namespace cerberus_explore_cpp
