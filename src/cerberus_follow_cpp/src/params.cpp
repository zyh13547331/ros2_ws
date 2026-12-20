// 参数声明 + 读取 + 夹取后处理。
//
// 每个 declare_parameter 的默认值必须与 cerberus_task/config/task_params.yaml
// 里的注释语义一致：yaml 里没写的字段（例如 depth_units、obstacle_interval）
// 就靠这里的默认值。改默认值时必须同步改 yaml 的注释，否则"标称值"和
// "实际值"会分叉，现场调参会以为是 yaml 生效了。
#include "cerberus_follow_cpp/params.hpp"

#include <cmath>

#include "cerberus_follow_cpp/util.hpp"

namespace cerberus_follow_cpp
{
namespace
{
// Humble 的 declare_parameter 直接返回值本身（不是 Parameter 对象），
// 所以要显式给模板参数再取，不能链式 .get<T>()。
double d(rclcpp::Node & n, const char * name, double def)
{
  return n.declare_parameter<double>(name, def);
}
std::string s(rclcpp::Node & n, const char * name, const char * def)
{
  return n.declare_parameter<std::string>(name, std::string(def));
}
bool b(rclcpp::Node & n, const char * name, bool def)
{
  return n.declare_parameter<bool>(name, def);
}
// int 参数在 ROS 里是 int64，显式窄化回来。
int i(rclcpp::Node & n, const char * name, int def)
{
  return static_cast<int>(n.declare_parameter<int64_t>(name, def));
}
}  // namespace

FollowParams load_params(rclcpp::Node & n)
{
  FollowParams p;

  // ---- 话题 ----
  p.detections_topic = s(n, "detections_topic", "/cerberus/detections");
  p.tracks_topic = s(n, "tracks_topic", "/cerberus/tracks");
  p.tracks_timeout = d(n, "tracks_timeout", 0.8);
  p.camera_info_topic = s(n, "camera_info_topic", "/camera/color/camera_info");
  p.depth_topic = s(n, "depth_topic", "/camera/depth/image_raw");
  p.scan_topic = s(n, "scan_topic", "/scan");
  p.mode_state_topic = s(n, "mode_state_topic", "/cerberus/mode/state");
  p.nav_cancel_topic = s(n, "nav_cancel_topic", "/cerberus/nav/cancel");
  p.status_topic = s(n, "status_topic", "/cerberus/task/status");
  p.global_frame = s(n, "global_frame", "map");
  p.base_frame = s(n, "base_frame", "base_footprint");

  // ---- 目标识别 ----
  p.target_class = s(n, "target_class", "person");
  p.min_confidence = d(n, "min_confidence", 0.45);
  p.ema_alpha = d(n, "ema_alpha", 0.35);

  // ---- 几何标定 ----
  p.follow_distance = d(n, "follow_distance", 1.00);
  p.distance_deadband = d(n, "distance_deadband", 0.05);
  p.camera_height = d(n, "camera_height", 0.140);
  p.distance_scale = d(n, "distance_scale", 1.0);
  p.bearing_offset = d(n, "bearing_offset", 0.0);
  p.min_distance = d(n, "min_distance", 0.50);
  p.max_distance = d(n, "max_distance", 4.0);

  // ---- 深度测距 ----
  p.use_depth = b(n, "use_depth", true);
  p.depth_timeout = d(n, "depth_timeout", 0.5);
  p.depth_units = d(n, "depth_units", 0.001);
  p.depth_min = d(n, "depth_min", 0.60);
  p.depth_max = d(n, "depth_max", 6.0);
  p.depth_roi_top = clamp(d(n, "depth_roi_top_ratio", 0.45), 0.0, 0.95);
  p.depth_percentile = clamp(d(n, "depth_percentile", 15.0), 0.0, 100.0);
  p.depth_min_points = i(n, "depth_min_points", 12);

  // ---- Nav2 跟随目标 ----
  p.navigate_to_pose_action = s(n, "navigate_to_pose_action", "/navigate_to_pose");
  p.goal_update_distance = d(n, "goal_update_distance", 0.40);
  p.goal_update_interval = d(n, "goal_update_interval", 1.0);
  p.goal_retry_interval = d(n, "goal_retry_interval", 2.0);
  p.control_rate = d(n, "control_rate", 20.0);

  // ---- 局部跟随 ----
  p.use_nav2 = b(n, "use_nav2", true);
  p.cmd_vel_topic = s(n, "cmd_vel_topic", "cmd_vel_follow");
  p.max_linear = d(n, "max_linear", 0.50);
  p.max_angular = d(n, "max_angular", 0.80);
  p.linear_gain = d(n, "linear_gain", 0.8);
  p.angular_gain = d(n, "angular_gain", 1.5);
  p.angular_deadband = d(n, "angular_deadband", 0.05);
  p.turn_in_place_angle = d(n, "turn_in_place_angle", 0.60);
  p.arc_steering = b(n, "arc_steering", true);
  p.arc_slowdown_span = d(n, "arc_slowdown_span", 0.55);
  p.slow_margin = d(n, "slow_margin", 0.50);
  p.goal_min_advance = d(n, "goal_min_advance", 0.45);

  // ---- 障碍防护 ----
  p.obstacle_check = b(n, "obstacle_check", true);
  p.obstacle_stride = std::max(1, i(n, "obstacle_stride", 4));
  p.obstacle_stop = d(n, "obstacle_stop", 0.45);
  p.obstacle_slow = d(n, "obstacle_slow", 0.90);
  p.obstacle_ground_ratio = d(n, "obstacle_ground_ratio", 0.75);
  p.obstacle_margin = d(n, "obstacle_margin", 0.25);
  p.obstacle_min_points = i(n, "obstacle_min_points", 8);
  p.obstacle_interval = d(n, "obstacle_interval", 0.10);
  p.obstacle_box_margin_px = i(n, "obstacle_box_margin_px", 24);

  // ---- 检测中断 ----
  p.detection_timeout = d(n, "detection_timeout", 0.5);
  p.uncertain_timeout = d(n, "uncertain_timeout", 0.25);
  p.uncertain_speed_scale = d(n, "uncertain_speed_scale", 0.5);
  p.safe_stop_hold = d(n, "safe_stop_hold", 2.0);
  p.search_restart_delay = d(n, "search_restart_delay", 5.0);
  p.ground_speed_scale = d(n, "ground_speed_scale", 0.7);

  // ---- 速度爬升曲线 ----
  p.speed_ramp_min = d(n, "speed_ramp_min", 0.50);
  p.speed_ramp_max = d(n, "speed_ramp_max", 1.00);
  p.speed_ramp_exp = d(n, "speed_ramp_exp", 1.0);
  p.nav_cmd_vel_topic = s(n, "nav_cmd_vel_topic", "cmd_vel");
  p.nav_cmd_timeout = d(n, "nav_cmd_timeout", 0.30);

  // ---- 搜索旋转 ----
  p.search_enabled = b(n, "search_enabled", true);
  p.search_angular = d(n, "search_angular", 0.35);
  p.search_duration = d(n, "search_duration", 20.0);
  p.search_direction = (d(n, "search_direction", 1.0) >= 0.0) ? 1.0 : -1.0;
  p.search_clearance = d(n, "search_clearance", 0.32);
  p.search_follow_bearing = b(n, "search_follow_bearing", true);
  p.search_bearing_gain = d(n, "search_bearing_gain", 1.0);

  // ---- 轮速饱和 ----
  p.track_mm = d(n, "track_mm", 324.0);
  p.wheel_limit = d(n, "wheel_limit_mmps", 500.0);

  // ---- 加速度 ----
  p.max_accel = d(n, "max_accel", 0.5);
  p.max_decel = d(n, "max_decel", 1.0);
  p.max_angular_accel = d(n, "max_angular_accel", 3.0);

  // ---- 安全 ----
  p.safety_arc = d(n, "safety_arc_deg", 25.0) * M_PI / 180.0;
  p.safety_stop = d(n, "safety_stop", 0.35);
  p.max_scan_range = d(n, "max_scan_range", 8.0);
  p.scan_timeout = d(n, "scan_timeout", 1.0);
  p.safety_min_points = i(n, "safety_min_points", 3);
  if (p.safety_min_points < 1) {
    p.safety_min_points = 1;
  }
  p.safety_near_margin = d(n, "safety_near_margin", 0.10);
  if (p.safety_near_margin < 0.0) {
    p.safety_near_margin = 0.0;
  }
  p.safety_body_half_length = d(n, "safety_body_half_length", 0.200);
  p.safety_body_half_width = d(n, "safety_body_half_width", 0.105);
  p.safety_lidar_x = d(n, "safety_lidar_x", 0.050);

  // ---- 丢失 ----
  p.lost_timeout = d(n, "lost_timeout", 2.0);

  return p;
}

}  // namespace cerberus_follow_cpp