// ros_probe 的 ROS 侧：订阅 /map /odom /battery_state /mode /scan /camera_info，
// 缓存最新快照并统计频率。1:1 移植自 ros_probe.py 的 Probe 类。
//
// 注意：所有回调只更新内存最新值（rclcpp 单线程 spin），HTTP 线程读快照。
#pragma once

#include <array>
#include <atomic>
#include <deque>
#include <memory>
#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"

#include "cerberus_probe_cpp/map_render.hpp"
#include "cerberus_probe_cpp/map_store.hpp"
#include "cerberus_probe_cpp/module_config.hpp"
#include "cerberus_probe_cpp/pose.hpp"
#include "cerberus_probe_cpp/process_ctl.hpp"

namespace cerberus_probe_cpp
{

struct Snapshot
{
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map;
  double map_at = 0.0;
  nav_msgs::msg::Odometry::ConstSharedPtr odom;
  double odom_at = 0.0;
  sensor_msgs::msg::BatteryState::ConstSharedPtr batt;
  double batt_at = 0.0;
  std::string mode;
};

class ProbeNode : public rclcpp::Node
{
public:
  ProbeNode(std::string stack_unit, std::string modules_file,
    bool restore_stack, std::string ws_dir, std::string maps_dir,
    std::string save_script);

  // ---- HTTP 层用的查询接口 ----
  Snapshot snapshot() const;
  double map_age() const;
  std::string system_json() const;
  std::string status_json() const;
  std::string modules_json() const;
  bool set_modules_json(const std::string & updates_json, std::string & message);

  // /map.png
  std::string map_png(int scale) const;

  // /pose：车在 map 系的位姿。网页显示的"位置"必须用它，
  // 不能用 /odom —— 两者相差一个 map->odom（实测可达 1m / 100°）。
  std::string pose_json() const;

  // 进程管理转发（HTTP 层不直接持有 ProcessCtl）
  ProcessCtl & processes() {return *proc_;}
  ModuleState module_state() const;

  double hz(const std::string & topic) const;

private:
  void tick(const std::string & topic);
  void on_map(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr & m);
  void on_odom(const nav_msgs::msg::Odometry::ConstSharedPtr & m);
  void on_odom_fused(const nav_msgs::msg::Odometry::ConstSharedPtr & m);
  void on_batt(const sensor_msgs::msg::BatteryState::ConstSharedPtr & m);
  void on_mode(const std_msgs::msg::String::ConstSharedPtr & m);
  void on_explore(const std_msgs::msg::String::ConstSharedPtr & m);
  void on_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & m);

  mutable std::mutex mutex_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  double map_at_ = 0.0;
  nav_msgs::msg::Odometry::ConstSharedPtr odom_;
  double odom_at_ = 0.0;
  // EKF 融合里程计（/odometry/filtered）。和 TF odom->base_footprint 同源、
  // 含 IMU 航向；/odom 是轮式里程计，静止时航向恒 0。两者不能混用。
  nav_msgs::msg::Odometry::ConstSharedPtr odom_fused_;
  double odom_fused_at_ = 0.0;
  sensor_msgs::msg::BatteryState::ConstSharedPtr batt_;
  double batt_at_ = 0.0;
  std::string mode_;
  // /cerberus/explore/state 的原始 JSON（探索节点没起就是空串）
  std::string explore_state_;
  double explore_at_ = 0.0;

  // 话题频率窗口：topic -> 单调时刻队列
  mutable std::mutex hz_mutex_;
  std::array<std::pair<std::string, std::deque<double>>, 3> stamps_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::string modules_file_;
  std::string maps_dir_;
  std::unique_ptr<ProcessCtl> proc_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_map_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_fused_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr sub_batt_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_mode_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_explore_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
};

}  // namespace cerberus_probe_cpp
