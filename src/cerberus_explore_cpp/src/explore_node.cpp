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
  // 地图"建立起来"的门槛：已知（非 unknown）格子总面积至少这么大（m²）。
  // 1.0 m² 在 0.05 m/px 下是 400 个已知格，远大于噪声，但对一个刚转开
  // 一圈的小房间又不会太高。低于这个面积就认为 slam 还没真正出图，
  // 不参与"探索完成"判定。
  ready_min_free_m2_ = declare_parameter<double>("ready_min_known_m2", 1.0);
  // 另外给一个硬下限：地图刚建立之后至少再观察这么多秒才允许收工。
  // 否则 slam 吐出第一帧完整地图的那一瞬间如果恰好没边界，仍会误判。
  ready_min_cycles_ = declare_parameter<double>("ready_min_cycles", 15.0);
  // 宣布「探索完成」要求的最小已知面积（m²）。房间/走廊通常 >20 m²；
  // 12 m² 是个保守下限：小到几平米就报完成几乎一定是车没动导致的假阳性。
  finish_min_known_m2_ = declare_parameter<double>("finish_min_known_m2", 12.0);
  params_.min_frontier_cells = std::max(
    1, static_cast<int>(declare_parameter<int>("min_frontier_cells", 10)));
  params_.min_goal_distance = declare_parameter<double>("min_goal_distance", 0.5);
  params_.max_goal_distance = declare_parameter<double>("max_goal_distance", 8.0);
  params_.goal_clearance = declare_parameter<double>("goal_clearance", 0.28);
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

/* 已知（free + occupied）格子的总面积，单位 m²。
   用来判断 slam 是否已经真的建出了东西：刚启动时 /map 往往是一张
   尺寸很小或全是 unknown 的图，这种图上一个 frontier 都不会有。 */
static double knownAreaM2(const Grid & g)
{
  if (!g.valid()) {
    return 0.0;
  }
  std::size_t known = 0;
  for (const auto v : g.cells) {
    if (v >= 0) {
      ++known;
    }
  }
  const double cell_m2 = g.resolution * g.resolution;
  return static_cast<double>(known) * cell_m2;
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

  /* slam 刚起来时 /map 已经"有"了（transient_local 会立刻给一帧），
     但内容是几乎全 unknown 的空白图。这种图上当然一个 frontier 都没有，
     若照样计入 no_candidate_cycles_，探索会在 8 秒内自己结束。
     实测日志：
       [explore_node] 等待 TF map -> base_footprint: extrapolation into the past
       [explore_node] 探索完成：连续 5 轮没有可用边界（累计 8 s）
     所以先确认地图真的长出了东西，再开始计"无边界"的轮次。 */
  if (!map_ready_) {
    const double known_m2 = knownAreaM2(grid_);
    if (known_m2 < ready_min_free_m2_) {
      publishState("wait_map_ready", 0);
      return;
    }
    map_ready_ = true;
    map_ready_mono_ = now;
    no_candidate_cycles_ = 0;
    RCLCPP_INFO(
      get_logger(), "地图已建立（已知 %.2f m²），开始寻找边界", known_m2);
  }
  // 地图刚建立的一小段时间内也不许收工：第一帧完整地图可能恰好没边界。
  const bool settle_done = (now - map_ready_mono_) >= ready_min_cycles_;

  /* 另一个极易踩的坑：车静止时 SLAM 不会扩展地图（没有新观测就没有新
     free 格），于是"已知面积"会一直停在几平米。这种状态下 frontier 全在
     半米内、目标必然失败，失败又把周边拉黑，5 轮之后探索就宣告"完成"。
     实测：free 只有 3.1 m² 就报完成，而雷达右侧明明能看到 4.3 m 开阔区。
     所以除了"面积够大"的起步门槛，结束判定还要求地图确实探得开 ——
     否则宁可继续尝试（配合下一次目标更远），也不要说"探索完成"骗人。 */
  const double known_now = knownAreaM2(grid_);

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
    /* 退避期内先不发：Nav2 刚被拒过，紧接着再问只会再拒一次，
       而且会把「被拒次数」快速堆到阈值，反而把正常目标拉黑。 */
    if (now < next_goal_mono_) {
      publishState("retry_wait", clusters.size());
      return;
    }
    no_candidate_cycles_ = 0;
    sendGoal(goal);
    publishState("goal_sent", clusters.size());
    return;
  }

  // 地图还在"热"的时候不要计数：这段时间没边界只说明图还没长开。
  if (!settle_done) {
    publishState("no_frontier", clusters.size());
    return;
  }

  if (++no_candidate_cycles_ >= finish_confirm_cycles_) {
    /* 地图还很小的时候不许宣布"探索完成"：那几乎一定是车没动、
       SLAM 没长图导致的假完成，而不是真的没边界了。 */
    if (known_now < finish_min_known_m2_) {
      if (no_candidate_cycles_ % 10 == 0) {
        RCLCPP_WARN(
          get_logger(),
          "暂无可用边界，但地图只有 %.1f m²（< %.1f），继续等待而不是结束",
          known_now, finish_min_known_m2_);
      }
      no_candidate_cycles_ = finish_confirm_cycles_ - 1;  // 卡在阈值下方
      publishState("no_frontier", clusters.size());
      return;
    }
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
  // 【CT-6】stamp 必须留 0（未定义），不能填 now()。
  // Nav2 planner 用 goal.header.stamp 查 map->odom 的 TF；探索目标存活可达
  // 120s，填 now() 后这个时间会落出 tf buffer，planner 每个 BT tick 报
  // Extrapolation into the past 并 abort，表现为「有目标但车不动」。
  // 与 follow 包 nav2_goal_client.cpp 的固定约定一致。
  msg.pose.header.stamp.sec = 0;
  msg.pose.header.stamp.nanosec = 0;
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
        /* 拒绝分两种，必须区分：
           ① Nav2 的 lifecycle 还没 activate 完 —— 实测 bt_navigator 比
              探索节点晚 2.5 s 才 connected with bond，这期间所有目标都
              回 false。若把这种拒绝也拉黑，一次启动时序抖动就会把
              所有可行边界拉黑，探索立刻"连续 5 轮无边界"自我结束。
           ② 这个边界真的去不了（costmap 里是致命障碍/离墙太近）。
           判据：连续几次被拒且次数少 → 当成①，退避重试不拉黑；
           连续被拒超过阈值 → 当成②，才拉黑。 */
        goal_active_ = false;
        goal_handle_.reset();
        ++reject_streak_;
        if (reject_streak_ <= 6) {
          // 1s,2s,3s... 递增退避，最多等 6s 再来
          const double backoff = std::min(6.0, static_cast<double>(reject_streak_));
          next_goal_mono_ = monoSeconds() + backoff;
          RCLCPP_WARN(
            get_logger(),
            "目标 (%.2f, %.2f) 被 Nav2 拒绝（第 %d 次，可能还没激活完），"
            "%.0f s 后重试", gx, gy, reject_streak_, backoff);
          return;
        }
        RCLCPP_WARN(
          get_logger(), "目标 (%.2f, %.2f) 连续 %d 次被拒，拉黑",
          gx, gy, reject_streak_);
        blacklist_.add(
          gx, gy, blacklist_radius_, blacklist_ttl_, monoSeconds());
        reject_streak_ = 0;
        return;
      }
      reject_streak_ = 0;
      // 【CT-7】记录本次目标 id，onResult 只处理当前目标的结果；
      // 若在 accept 前已经请求取消，立刻撤销（避免残留目标驱动车）。
      goal_handle_ = handle;
      goal_id_ = handle->get_goal_id();
      has_goal_id_ = true;
      if (cancel_on_accept_) {
        cancel_on_accept_ = false;
        cancel_requested_ = true;
        goal_client_->async_cancel_goal(handle);
        goal_active_ = false;
        goal_handle_.reset();
        has_goal_id_ = false;
      }
    };
  options.result_callback =
    [this](const GoalHandle::WrappedResult & result) {onResult(result);};

  goal_ = goal;
  goal_active_ = true;
  cancel_requested_ = false;
  cancel_on_accept_ = false;
  has_goal_id_ = false;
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
  } else if (goal_active_) {
    // 【CT-7】accept 响应还没回来：记下来，响应一到立刻撤销
    cancel_on_accept_ = true;
  }
  goal_active_ = false;
  goal_handle_.reset();
  has_goal_id_ = false;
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
  // 【CT-7】只处理当前目标的结果：抢占/撤销后旧目标的结果也会回调到这里，
  // 若不比对 goal id 会把新目标当失败并拉黑其位置。
  if (has_goal_id_ && result.goal_id != goal_id_) {
    return;
  }
  const bool cancelled_by_us = cancel_requested_;
  cancel_requested_ = false;
  cancel_on_accept_ = false;
  has_goal_id_ = false;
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
