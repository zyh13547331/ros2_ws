// ros_probe 的 ROS 侧：订阅 /map /odom /battery_state /mode /scan /camera_info，
// 缓存最新快照并统计频率。1:1 移植自 ros_probe.py 的 Probe 类。
//
// 注意：所有回调只更新内存最新值（rclcpp 单线程 spin），HTTP 线程读快照。
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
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
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/string.hpp"

#include "cerberus_msgs/msg/task_status.hpp"
#include "cerberus_msgs/msg/detection_array.hpp"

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
  // 每收到一帧 /map 自增；前端据此判断地图是否真的变了（可替代 mapping_running）
  std::uint64_t map_seq = 0;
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
    std::string save_script, bool sim_mode = false);

  // ---- HTTP 层用的查询接口 ----
  Snapshot snapshot() const;
  double map_age() const;
  std::string system_json() const;
  std::string status_json() const;
  // 【2026-12-12】健康看板：每个功能模块最后一次收到数据的时刻。
  //
  // 为什么需要：以前网页只看得到「整机栈 active/stopped」和「建图
  // running/not」，这两个都是【进程级】状态。而节点进程活着却不干活
  // 是完全可能的，本车实际踩过三种：
  //   ① 语音节点根本没启动（LAUNCH_ARGS 里漏了 use_voice:=true），
  //      网页上完全看不出来，现场「喊不醒」只能靠翻日志；
  //   ② 相机崩在 liborbbec.so 里、launch 每 4s 拉起一次，
  //      栈仍然报 active，但一帧图都没有；
  //   ③ 雷达 turnOn 失败后以 0 退出（已修，但同类问题还会有）。
  // 判据必须是「消息新鲜度」而不是「进程存在」—— 存在但不出数据等于死。
  std::string health_json() const;
  std::string modules_json() const;
  bool set_modules_json(const std::string & updates_json, std::string & message);

  // /map.png
  // draw_robot=false 时返回纯地图（不含车位姿）。
  // 网页把车标拆成独立图层用 /map/meta 的 robot 字段驱动，
  // 这样车能动而地图不用重下——原来车标烤在 PNG 里，6s 才动一次。
  std::string map_png(int scale, bool draw_robot) const;

  // /map/meta：地图坐标系元数据（分辨率/原点/宽高/车位姿）。
  // 前端靠它把点击的像素换算成 map 系米制坐标，不渲染 PNG，几乎不吃 CPU。
  std::string map_meta_json() const;

  // /pose：车在 map 系的位姿。网页显示的"位置"必须用它，
  // 不能用 /odom —— 两者相差一个 map->odom（实测可达 1m / 100°）。
  std::string pose_json() const;

  // /scan.json：一圈激光按方向压缩成固定条数，外加三路超声波。
  // 遥控时车看不到四周，画面旁边要一圈实时距离环；590 点原始数据
  // 对浏览器太重（8.5Hz x 590），这里降到 sector_count 条，几 KB。
  std::string scan_json(int sector_count) const;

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
  void on_follow_status(const cerberus_msgs::msg::TaskStatus::ConstSharedPtr & m);
  void on_voice_status(const std_msgs::msg::String::ConstSharedPtr & m);

  mutable std::mutex mutex_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  double map_at_ = 0.0;
  std::uint64_t map_seq_ = 0;

  // /map.png 渲染结果缓存。
  //
  // 为什么需要：面板每 2~3 秒就请求一次 /map.png（桌面浮层 scale=3，
  // 移动端 scale=2~4），而每次请求都要重新把整张地图转成 RGB 再压 PNG
  // ——scale=3 时是 1074x711，光编码就要处理 2.3MB。实测 ros_probe_cpp
  // 因此常年吃 14% 单核，比 planner_server 还高。地图只在建图时才变，
  // 复用上一次的结果即可。
  //
  // 键用「地图对象地址 + scale + 是否画车」：
  //   - 每来一帧 /map，on_map() 会把 map_ 换成新的 shared_ptr，地址必变，
  //     缓存自然失效；
  //   - 我们持有旧 map_ 期间该地址不可能被复用，所以地址当身份是安全的；
  //   - 不拿 header.stamp 当键：有些发布端每帧都刷新 stamp 但内容没变，
  //     那会让缓存永远命中不了。
  struct PngCache
  {
    const void * map_id = nullptr;
    int scale = 0;
    bool draw_robot = false;
    bool valid = false;
    std::string png;
  };
  mutable std::mutex png_mutex_;
  mutable PngCache png_cache_;

  nav_msgs::msg::Odometry::ConstSharedPtr odom_;
  double odom_at_ = 0.0;
  // EKF 融合里程计（/odometry/filtered）。和 TF odom->base_footprint 同源、
  // 含 IMU 航向；/odom 是轮式里程计，静止时航向恒 0。两者不能混用。
  nav_msgs::msg::Odometry::ConstSharedPtr odom_fused_;
  double odom_fused_at_ = 0.0;
  sensor_msgs::msg::BatteryState::ConstSharedPtr batt_;
  double batt_at_ = 0.0;
  std::string mode_;

  // 一圈激光：只留最新一帧，HTTP 侧按需压成扇区。
  // 存整帧而不是预先算好扇区，是为了让 /scan.json 的 sector_count 可调。
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  double scan_at_ = 0.0;

  // 三路超声波（底盘上报：正前 center 朝 +x，左右两侧 left/right 朝 ±y 90°）。
  // range_min 0.02 远小于激光的 0.10，专门补正前贴脸距离。
  std::array<sensor_msgs::msg::Range, 3> us_;
  std::array<bool, 3> us_valid_{{false, false, false}};
  std::array<double, 3> us_at_{{0.0, 0.0, 0.0}};
  void on_us(const sensor_msgs::msg::Range::ConstSharedPtr & m, size_t idx);
  // /cerberus/explore/state 的原始 JSON（探索节点没起就是空串）
  std::string explore_state_;
  double explore_at_ = 0.0;

  // 话题频率窗口：topic -> 单调时刻队列
  //
  // 【2026-12-12】从 3 个扩到 8 个：健康看板要判断「各功能是不是真在出数据」，
  // 而原来只有 /scan、/camera/color/image_raw、另一条在用的统计。
  // 注意：往这里加话题都必须真的在构造函数里订阅，否则 hz() 永远返回 0。
  mutable std::mutex hz_mutex_;
  std::array<std::pair<std::string, std::deque<double>>, 8> stamps_;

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
  std::array<rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr, 3> sub_us_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Subscription<cerberus_msgs::msg::DetectionArray>::SharedPtr sub_det_;
  rclcpp::Subscription<cerberus_msgs::msg::DetectionArray>::SharedPtr sub_track_;
  rclcpp::Subscription<cerberus_msgs::msg::TaskStatus>::SharedPtr sub_follow_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_voice_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_voice_level_;

  // ---- 健康看板用的话题新鲜度 ----
  // 存「最后一次收到的墙钟时刻」，-1 表示本次启动以来从未收到。
  // 用墙钟不用 ROS 时钟：这些时间只用来和 wall_now() 做差，
  // 而 ROS 时钟在仿真/时间源异常时会跳变，反而不可靠。
  //
  // mutable 是必须的：health_json() 是 const 方法（HTTP 线程读快照），
  // 但读它同样要加锁。同理 hz_mutex_ 也是 mutable。
  mutable std::mutex health_mutex_;
  double h_scan_ = -1.0;        // /scan（激光雷达）
  double h_cam_ = -1.0;         // /camera/color/camera_info（相机）
  double h_det_ = -1.0;         // /cerberus/detections（视觉检测）
  double h_track_ = -1.0;       // /cerberus/tracks（跟踪）
  double h_follow_ = -1.0;      // /cerberus/task/status（跟随状态机心跳，4Hz）
  double h_mode_ = -1.0;        // /cerberus/mode/state（模式仲裁器，1Hz）
  double h_voice_ = -1.0;       // /cerberus/voice/level（语音电平，仅说话时有）
  double h_odom_ = -1.0;        // /odometry/filtered（EKF 融合里程计）
  std::string voice_state_;     // 语音状态机的 state 字段（awake/idle/...）
  double h_voice_state_ = -1.0;
  std::string follow_state_;    // 跟随状态机的 state 字段
  std::string mode_state_;
  bool nav_active_ = false;     // 由 status 调用时读取；这里只存结果
};

}  // namespace cerberus_probe_cpp
