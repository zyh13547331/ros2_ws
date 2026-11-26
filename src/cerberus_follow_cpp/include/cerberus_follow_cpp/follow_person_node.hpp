// 跟随节点：订阅装配 + 控制周期。
//
// 只做「把 ROS 消息喂给各算法模块，再把决策发出去」这一件事。
// 测距、选择、安全、控速、搜索各有自己的文件，本文件不含任何
// 三角函数或状态机细节 —— 这是拆分的核心收益：改控制律不用碰订阅，
// 加话题不用碰控速。
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <cerberus_msgs/msg/detection_array.hpp>
#include <cerberus_msgs/msg/task_status.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>

#include "cerberus_follow_cpp/depth_frame.hpp"
#include "cerberus_follow_cpp/follow_control.hpp"
#include "cerberus_follow_cpp/motion_guard.hpp"
#include "cerberus_follow_cpp/nav2_goal_client.hpp"
#include "cerberus_follow_cpp/params.hpp"
#include "cerberus_follow_cpp/scan_view.hpp"
#include "cerberus_follow_cpp/search_planner.hpp"
#include "cerberus_follow_cpp/state_reporter.hpp"
#include "cerberus_follow_cpp/target_tracker.hpp"
#include "cerberus_follow_cpp/tf_math.hpp"
#include "cerberus_follow_cpp/velocity_shaper.hpp"

namespace cerberus_follow_cpp
{
class FollowPersonNode : public rclcpp::Node
{
public:
  explicit FollowPersonNode(const rclcpp::NodeOptions & options);
  ~FollowPersonNode() override;

  // 停机：撤目标 + 停速。main 收到 SIGINT 后调用。
  void shutdown_follow();

private:
  // ---- 输入回调 ----
  void on_mode(const std_msgs::msg::String::SharedPtr msg);
  void on_nav_cancel(const std_msgs::msg::String::SharedPtr msg);
  void on_camera_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void on_depth(const sensor_msgs::msg::Image::SharedPtr msg);
  void on_tracks(const cerberus_msgs::msg::DetectionArray::SharedPtr msg);
  void on_detections(const cerberus_msgs::msg::DetectionArray::SharedPtr msg);
  void handle_detections(
    const cerberus_msgs::msg::DetectionArray::SharedPtr & msg, bool from_tracks);
  void on_nav_cmd(const geometry_msgs::msg::Twist::SharedPtr msg);

  // ---- 控制周期 ----
  void tick();
  void direct_follow(
    double dist, double bearing, double age, const BoxPx * last_det);
  void publish_shaped(double dist, double scale);
  void search_rotate();

  // ---- 输出 ----
  void publish_velocity(double linear, double angular);
  void publish_status();
  void set_state(FollowState s, const std::string & detail);
  void cancel_navigation(bool stop);

  // TF 相关
  bool lookup_camera_transform(
    const builtin_interfaces::msg::Time & stamp, Transform3 & out);
  bool lookup_robot_transform(Transform3 & out);

  const char * source_name() const;

  // ---- 参数与配置 ----
  FollowParams p_;
  RangeConfig range_cfg_;
  ShapeConfig shape_cfg_;
  ControlConfig ctrl_cfg_;
  GuardConfig guard_cfg_;
  SearchConfig search_cfg_;

  // ---- 算法模块 ----
  TargetPicker picker_;
  ScanView scan_;
  VelocityShaper shaper_;
  MotionGuard guard_;
  SearchPlanner search_;
  StateReporter reporter_;
  std::unique_ptr<Nav2GoalClient> nav2_;

  // ---- 传感器缓存 ----
  Intrinsics intr_;
  std::string camera_frame_;
  // 深度帧的内存由 ROS 消息持有；这里保留一份 SharedPtr 保证生命周期。
  sensor_msgs::msg::Image::SharedPtr depth_msg_;
  DepthFrame depth_;
  double depth_stamp_ = 0.0;
  bool depth_warned_ = false;

  double tracks_stamp_ = -1e9;
  BoxPx last_det_;
  bool has_last_det_ = false;

  // 方位线索：丢人之后视野里什么都没有，只剩这个能说明人往哪边走了。
  bool has_last_bearing_ = false;
  double last_bearing_ = 0.0;
  double last_bearing_at_ = 0.0;
  double bearing_rate_ = 0.0;

  // Nav2 速度流
  double nav_v_ = 0.0;
  double nav_w_ = 0.0;
  double nav_stamp_ = 0.0;

  bool active_ = false;
  bool scan_warned_ = false;
  bool tf_warned_ = false;
  int future_clamp_count_ = 0;
  std::string target_transform_error_;
  RangeSource source_ = RangeSource::None;

  // ---- ROS 接口 ----
  rclcpp::Publisher<cerberus_msgs::msg::TaskStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

}  // namespace cerberus_follow_cpp