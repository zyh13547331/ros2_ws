// 跟随节点的全部参数，单独一个结构体。
//
// 为什么单独拆出来：原 Python 版把一个 100+ 字段的 self.xxx 平铺在 __init__ 里，
// 任何一个算法模块想读参数都得拿着整个 Node。现在算法模块只依赖这个结构体，
// 既不碰 ROS 也不碰节点，单元测试可以直接构造一个 FollowParams。
#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>

namespace cerberus_follow_cpp
{
struct FollowParams
{
  // ---- 话题 ----
  std::string detections_topic;
  std::string tracks_topic;
  double tracks_timeout = 0.8;
  std::string camera_info_topic;
  std::string depth_topic;
  std::string scan_topic;
  std::string mode_state_topic;
  std::string nav_cancel_topic;
  std::string status_topic;
  std::string global_frame;
  std::string base_frame;

  // ---- 目标识别 ----
  std::string target_class;
  double min_confidence = 0.45;
  double ema_alpha = 0.35;

  // ---- 几何标定 ----
  double follow_distance = 1.0;
  double distance_deadband = 0.05;
  double camera_height = 0.140;
  double distance_scale = 1.0;
  double bearing_offset = 0.0;
  double min_distance = 0.50;
  double max_distance = 4.0;

  // ---- 深度测距 ----
  bool use_depth = true;
  double depth_timeout = 0.5;
  double depth_units = 0.001;
  double depth_min = 0.60;
  double depth_max = 6.0;
  double depth_roi_top = 0.45;
  double depth_percentile = 15.0;
  int depth_min_points = 12;

  // ---- Nav2 跟随目标 ----
  std::string navigate_to_pose_action;
  double goal_update_distance = 0.40;
  double goal_update_interval = 1.0;
  double goal_retry_interval = 2.0;
  double control_rate = 20.0;

  // ---- 局部跟随 ----
  bool use_nav2 = true;
  std::string cmd_vel_topic;
  double max_linear = 0.50;
  double max_angular = 0.80;
  double linear_gain = 0.8;
  double angular_gain = 1.5;
  double angular_deadband = 0.05;
  double turn_in_place_angle = 0.60;
  bool arc_steering = true;
  double arc_slowdown_span = 0.55;
  double slow_margin = 0.50;
  double goal_min_advance = 0.45;

  // ---- 障碍防护 ----
  bool obstacle_check = true;
  int obstacle_stride = 4;
  double obstacle_stop = 0.45;
  double obstacle_slow = 0.90;
  double obstacle_ground_ratio = 0.75;
  double obstacle_margin = 0.25;
  int obstacle_min_points = 8;
  double obstacle_interval = 0.10;
  int obstacle_box_margin_px = 24;

  // ---- 检测中断 ----
  double detection_timeout = 0.5;
  double uncertain_timeout = 0.25;
  double uncertain_speed_scale = 0.5;
  double safe_stop_hold = 2.0;
  double search_restart_delay = 5.0;
  double ground_speed_scale = 0.7;

  // ---- 速度爬升曲线 ----
  double speed_ramp_min = 0.50;
  double speed_ramp_max = 1.00;
  // 爬升曲线形状指数；1=线性(旧)，2=近端更软
  double speed_ramp_exp = 1.0;
  std::string nav_cmd_vel_topic;
  double nav_cmd_timeout = 0.30;

  // ---- 丢目标后的搜索旋转 ----
  bool search_enabled = true;
  double search_angular = 0.35;
  double search_duration = 20.0;
  double search_direction = 1.0;
  double search_clearance = 0.32;
  bool search_follow_bearing = true;
  double search_bearing_gain = 1.0;

  // ---- 底盘轮速饱和 ----
  double track_mm = 324.0;
  double wheel_limit = 500.0;

  // ---- 加速度限制 ----
  double max_accel = 0.5;
  double max_decel = 1.0;
  double max_angular_accel = 3.0;

  // ---- 安全 ----
  double safety_arc = 0.0;   // 弧度，由 safety_arc_deg 换算
  double safety_stop = 0.35;
  double max_scan_range = 8.0;
  double scan_timeout = 1.0;
  // 孤立点过滤：窗口内至少这么多 beam 落在 safety_stop 附近才算真障碍。
  // 1 = 关闭过滤（回到「单点即否决」的老行为）。
  int safety_min_points = 3;
  double safety_near_margin = 0.10;
  // 车体轮廓（半长 / 半宽）。该矩形内的激光读数视为车载附件丢弃。
  // <= 0 关闭。默认取自 URDF：0.400/2、0.210/2；lidar_x 取 URDF lidar x=+50mm。
  double safety_body_half_length = 0.200;
  double safety_body_half_width = 0.105;
  double safety_lidar_x = 0.050;

  // ---- 目标丢失 ----
  double lost_timeout = 2.0;
};

// 从 ROS 参数服务器读取全部参数（声明 + 取值 + 夹取后处理）。
//
// 声明顺序与原 Python 版一致，这样 `ros2 param dump` 出来的文件可以直接
// 喂给 C++ 版，不需要人工改字段名或补缺省。
FollowParams load_params(rclcpp::Node & node);

}  // namespace cerberus_follow_cpp