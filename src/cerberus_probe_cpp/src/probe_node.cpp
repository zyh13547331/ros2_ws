#include "cerberus_probe_cpp/probe_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <nlohmann/json.hpp>

namespace cerberus_probe_cpp
{

using json = nlohmann::json;

namespace
{
double wall_now()
{
  return std::chrono::duration<double>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}
double mono_now()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

ProbeNode::ProbeNode(
  std::string stack_unit, std::string modules_file, bool restore_stack,
  std::string ws_dir, std::string maps_dir, std::string save_script,
  bool sim_mode)
: rclcpp::Node("ros_probe")
{
  modules_file_ = std::move(modules_file);
  maps_dir_ = std::move(maps_dir);
  proc_ = std::make_unique<ProcessCtl>(
    std::move(stack_unit), std::move(ws_dir), std::move(save_script),
    restore_stack, sim_mode);

  stamps_[0].first = "/scan";
  stamps_[1].first = "/odom";
  stamps_[2].first = "/camera/color/image_raw";

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1))
    .transient_local().reliable();
  sub_map_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", map_qos,
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {on_map(m);});
  sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odom", 10,
    [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odom(m);});
  sub_odom_fused_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odometry/filtered", 10,
    [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odom_fused(m);});
  sub_batt_ = create_subscription<sensor_msgs::msg::BatteryState>(
    "/battery_state", 10,
    [this](sensor_msgs::msg::BatteryState::ConstSharedPtr m) {on_batt(m);});
  sub_mode_ = create_subscription<std_msgs::msg::String>(
    "/cerberus/mode/state", 10,
    [this](std_msgs::msg::String::ConstSharedPtr m) {on_mode(m);});
  // 自主探索的状态（探索节点发的 JSON）。没起探索节点时这里就是空的，
  // 面板据此判断要不要显示探索进度。
  sub_explore_ = create_subscription<std_msgs::msg::String>(
    "/cerberus/explore/state", 10,
    [this](std_msgs::msg::String::ConstSharedPtr m) {on_explore(m);});

  auto be_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
  // /scan 既要统计频率，也要给 /scan.json 提供数据，所以缓存最新整帧。
  // 用 SensorDataQoS 的 depth=1：宁可丢旧帧，也不要积压（本机 CPU 紧张）。
  sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", be_qos,
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
      {
        std::lock_guard<std::mutex> lk(mutex_);
        scan_ = m;
        scan_at_ = wall_now();
      }
      {
        std::lock_guard<std::mutex> lk(health_mutex_);
        h_scan_ = wall_now();
      }
      tick("/scan");
    });

  // 超声波三路：正前 center 朝 +x，左右两侧 left/right 朝 ±y 90°。底盘没接时不会回调，
  // /scan.json 里对应字段就是 null，前端据此隐藏那几条近距离指示。
  static const char * kUsTopics[3] = {
    "/ultrasonic/left", "/ultrasonic/center", "/ultrasonic/right"};
  for (size_t i = 0; i < 3; ++i) {
    sub_us_[i] = create_subscription<sensor_msgs::msg::Range>(
      kUsTopics[i], 10,
      [this, i](sensor_msgs::msg::Range::ConstSharedPtr m) {on_us(m, i);});
  }
  // 相机帧率用 camera_info 测（与 image 同频），不订 image_raw：
  // 订整帧 640x480x3 会给本已满载的板子凭空加一路 DDS 拷贝+反序列化
  sub_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    "/camera/color/camera_info", be_qos,
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr) {
      {
        std::lock_guard<std::mutex> lk(health_mutex_);
        h_cam_ = wall_now();
      }
      tick("/camera/color/image_raw");
    });

  // ------------------------------------------------------------------
  // 【2026-12-12】健康看板：给每个功能模块订一个「心跳」话题。
  //
  // 为什么不能只看进程/节点存在：节点活着但不出数据是完全可能的，
  // 本车实际踩过：语音节点根本没启动（网页看不出来）；相机崩在
  // liborbbec.so 里、launch 每 4s 拉起一次，栈仍报 active 但一帧图没有。
  // 所以判据统一用「最后一次收到消息的时刻」。
  //
  // 全部用 best_effort：这些发布端多为 BEST_EFFORT，用 reliable 会
  // QoS 不兼容而收不到任何东西（实测踩过，报 incompatible RELIABILITY）。
  // ------------------------------------------------------------------
  // 视觉检测：vision_node 输出
  sub_det_ = create_subscription<cerberus_msgs::msg::DetectionArray>(
    "/cerberus/detections", be_qos,
    [this](cerberus_msgs::msg::DetectionArray::ConstSharedPtr) {
      std::lock_guard<std::mutex> lk(health_mutex_);
      h_det_ = wall_now();
    });
  // 跟踪：byte_tracker 输出
  sub_track_ = create_subscription<cerberus_msgs::msg::DetectionArray>(
    "/cerberus/tracks", be_qos,
    [this](cerberus_msgs::msg::DetectionArray::ConstSharedPtr) {
      std::lock_guard<std::mutex> lk(health_mutex_);
      h_track_ = wall_now();
    });
  // 跟随状态机：4Hz 常发，很好用
  sub_follow_ = create_subscription<cerberus_msgs::msg::TaskStatus>(
    "/cerberus/task/status", be_qos,
    [this](cerberus_msgs::msg::TaskStatus::ConstSharedPtr m) {on_follow_status(m);});
  // 语音状态机：只在事件时发（awake/cmd/consult/idle），
  // 注意它【不是心跳】—— 长时间 idle 不发是正常的，
  // 所以不能用它判死活，只能拿来显示当前状态。
  sub_voice_ = create_subscription<std_msgs::msg::String>(
    "/cerberus/voice/status", be_qos,
    [this](std_msgs::msg::String::ConstSharedPtr m) {on_voice_status(m);});
  // 麦克风电平：只在说话时才发，纯粹用来显示「麦克风到底收到声音没」，
  // 不参与死活判定（安静时长期没有是正常的）。
  sub_voice_level_ = create_subscription<std_msgs::msg::String>(
    "/cerberus/voice/level", be_qos,
    [this](std_msgs::msg::String::ConstSharedPtr) {
      std::lock_guard<std::mutex> lk(health_mutex_);
      h_voice_ = wall_now();
    });

  // /odometry/filtered 已经在上面订了，这里只补时间戳。
  // （on_odom_fused 里写 h_odom_）
  RCLCPP_INFO(get_logger(), "ros_probe (C++) started");
}

void ProbeNode::on_us(
  const sensor_msgs::msg::Range::ConstSharedPtr & m, size_t idx)
{
  if (idx >= 3) {
    return;
  }
  std::lock_guard<std::mutex> lk(mutex_);
  us_[idx] = *m;
  us_valid_[idx] = std::isfinite(m->range) &&
    m->range >= m->min_range && m->range <= m->max_range;
  us_at_[idx] = wall_now();
}

std::string ProbeNode::scan_json(int sector_count) const
{
  sector_count = std::max(8, std::min(720, sector_count));
  const double now = wall_now();

  sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
  double scan_at = 0.0;
  std::array<sensor_msgs::msg::Range, 3> us;
  std::array<bool, 3> us_ok;
  std::array<double, 3> us_at;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    scan = scan_;
    scan_at = scan_at_;
    us = us_;
    us_ok = us_valid_;
    us_at = us_at_;
  }

  // 每格记该角度扇区内的最小距离；没有有效回波就是 null（前端透明处理）。
  // 用 ±半格宽度聚合而不是单点采样：单点会漏掉细柱子和桌腿。
  std::vector<double> bins(static_cast<size_t>(sector_count), -1.0);
  int points = 0;
  if (scan) {
    const double two_pi = 2.0 * M_PI;
    double dir = scan->angle_min;
    for (float r : scan->ranges) {
      const double a = dir;
      dir += scan->angle_increment;
      if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) {
        continue;
      }
      ++points;
      // 角度归一到 [0, 2pi)，再映射到格号
      double t = std::fmod(a - scan->angle_min, two_pi);
      if (t < 0.0) {
        t += two_pi;
      }
      int b = static_cast<int>(t / two_pi * sector_count);
      if (b < 0) {
        b = 0;
      }
      if (b >= sector_count) {
        b = sector_count - 1;
      }
      double & cur = bins[static_cast<size_t>(b)];
      if (cur < 0.0 || r < cur) {
        cur = r;
      }
    }
  }

  json bins_json = json::array();
  for (double v : bins) {
    bins_json.push_back(v < 0.0 ? json(nullptr) : json(std::round(v * 100.0) / 100.0));
  }

  const bool fresh = scan && (now - scan_at) < 2.0;
  json us_json = json::array();
  static const char * kNames[3] = {"left", "center", "right"};
  for (size_t i = 0; i < 3; ++i) {
    if (!us_ok[i] || (now - us_at[i]) > 2.0) {
      us_json.push_back(nullptr);
      continue;
    }
    us_json.push_back(json{
        {"name", kNames[i]},
        {"range", std::round(us[i].range * 100.0) / 100.0},
        {"frame", us[i].header.frame_id},
        {"fov", std::round(us[i].field_of_view * 1000.0) / 1000.0},
      });
  }

  json out{
    {"ok", true},
    {"fresh", fresh},
    {"frame_id", scan ? scan->header.frame_id : std::string()},
    {"age_s", scan ? json(std::round((now - scan_at) * 10.0) / 10.0) : json(nullptr)},
    {"angle_min", scan ? scan->angle_min : 0.0},
    {"angle_max", scan ? scan->angle_max : 0.0},
    {"range_min", scan ? scan->range_min : 0.0},
    {"range_max", scan ? scan->range_max : 0.0},
    {"points", points},
    {"sector_count", sector_count},
    {"bins", bins_json},
    {"ultrasonic", us_json},
  };
  return out.dump();
}

void ProbeNode::on_map(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr & m)
{
  std::lock_guard<std::mutex> lk(mutex_);
  map_ = m;
  map_at_ = wall_now();
  ++map_seq_;
}

void ProbeNode::on_odom(const nav_msgs::msg::Odometry::ConstSharedPtr & m)
{
  {
    std::lock_guard<std::mutex> lk(mutex_);
    odom_ = m;
    odom_at_ = wall_now();
  }
  tick("/odom");
}

void ProbeNode::on_batt(const sensor_msgs::msg::BatteryState::ConstSharedPtr & m)
{
  std::lock_guard<std::mutex> lk(mutex_);
  batt_ = m;
  batt_at_ = wall_now();
}

void ProbeNode::on_mode(const std_msgs::msg::String::ConstSharedPtr & m)
{
  std::string s = m->data;
  std::transform(s.begin(), s.end(), s.begin(),
    [](unsigned char c) {return std::tolower(c);});
  {
    std::lock_guard<std::mutex> lk(health_mutex_);
    h_mode_ = wall_now();
    mode_state_ = s;
  }
  std::lock_guard<std::mutex> lk(mutex_);
  mode_ = s;
}

void ProbeNode::on_explore(const std_msgs::msg::String::ConstSharedPtr & m)
{
  std::lock_guard<std::mutex> lk(mutex_);
  explore_state_ = m->data;
  explore_at_ = wall_now();
}

void ProbeNode::on_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr &)
{
  tick("/camera/color/image_raw");
}

void ProbeNode::tick(const std::string & topic)
{
  std::lock_guard<std::mutex> lk(hz_mutex_);
  for (auto & entry : stamps_) {
    if (entry.first == topic) {
      entry.second.push_back(mono_now());
      if (entry.second.size() > 64) {
        entry.second.pop_front();
      }
      return;
    }
  }
}

double ProbeNode::hz(const std::string & topic) const
{
  std::lock_guard<std::mutex> lk(hz_mutex_);
  const double window = 5.0;
  const double t0 = mono_now() - window;
  for (const auto & entry : stamps_) {
    if (entry.first != topic) {
      continue;
    }
    int n = 0;
    for (double t : entry.second) {
      if (t >= t0) {
        ++n;
      }
    }
    return n > 0 ? std::round(n / window * 10.0) / 10.0 : 0.0;
  }
  return 0.0;
}

void ProbeNode::on_odom_fused(const nav_msgs::msg::Odometry::ConstSharedPtr & m)
{
  {
    std::lock_guard<std::mutex> lk(health_mutex_);
    h_odom_ = wall_now();
  }
  std::lock_guard<std::mutex> lk(mutex_);
  odom_fused_ = m;
  odom_fused_at_ = wall_now();
}

void ProbeNode::on_follow_status(
  const cerberus_msgs::msg::TaskStatus::ConstSharedPtr & m)
{
  std::lock_guard<std::mutex> lk(health_mutex_);
  h_follow_ = wall_now();
  follow_state_ = m->state;
}

void ProbeNode::on_voice_status(const std_msgs::msg::String::ConstSharedPtr & m)
{
  // 语音状态是 JSON 字符串（{"state":"awake",...}）。
  // 解析失败不影响存活判定，只影响显示；异常一律当空串。
  std::string state;
  try {
    const auto j = json::parse(m->data);
    if (j.is_object() && j.contains("state") && j["state"].is_string()) {
      state = j["state"].get<std::string>();
    }
  } catch (const std::exception &) {
    state.clear();
  }
  std::lock_guard<std::mutex> lk(health_mutex_);
  h_voice_state_ = wall_now();
  voice_state_ = std::move(state);
}

Snapshot ProbeNode::snapshot() const
{
  std::lock_guard<std::mutex> lk(mutex_);
  Snapshot s;
  s.map = map_;
  s.map_at = map_at_;
  s.map_seq = map_seq_;
  // 优先 /odometry/filtered：它和 TF odom->base_footprint 同源（含 IMU 航向），
  // 而 /odom 是轮式里程计，静止时航向恒 0 —— 混用会让位置和地图对不上。
  // 注意不能用时间戳比较：两个话题都在高频刷新，谁后到就用谁会让显示来回跳。
  const bool fused_fresh = odom_fused_ && (wall_now() - odom_fused_at_) < 1.0;
  if (fused_fresh) {
    s.odom = odom_fused_;
    s.odom_at = odom_fused_at_;
  } else {
    s.odom = odom_;
    s.odom_at = odom_at_;
  }
  s.batt = batt_;
  s.batt_at = batt_at_;
  s.mode = mode_;
  return s;
}

double ProbeNode::map_age() const
{
  std::lock_guard<std::mutex> lk(mutex_);
  return map_at_ > 0.0 ? (wall_now() - map_at_) : -1.0;
}

ModuleState ProbeNode::module_state() const
{
  return read_module_state(modules_file_);
}

bool ProbeNode::set_modules_json(
  const std::string & updates_json, std::string & message)
{
  ModuleState st = read_module_state(modules_file_);
  std::string err;
  if (!apply_module_updates(st, updates_json, err)) {
    message = err;
    return false;
  }
  if (proc_->mapping_running()) {
    message = "建图正在运行；请先停止建图，再修改整机模块";
    return false;
  }
  if (!write_module_state(modules_file_, st, err)) {
    message = "保存模块设置失败：" + err;
    return false;
  }
  if (proc_->sim_mode()) {
    // 仿真整机栈是 run_demo 起的 full.launch.py，没法由 probe 自己重启；
    // 配置写到 --modules-file 指定的仿真文件，重启 run_demo 后生效。
    message = "配置已保存（仿真中需重启 run_demo 后生效）";
    return true;
  }
  if (proc_->stack_active()) {
    // 必须把 control_stack 的结果传出去：以前这里是 (void) 丢弃返回值，
    // 而 control_stack 会把 message 覆盖成失败原因，网页只看到
    // 「不支持的整机操作」，配置却已落盘、栈没重启，新设置不生效。
    std::string ctl_msg;
    const bool ok = proc_->control_stack("restart", ctl_msg);
    message = ok ? ("配置已保存，" + ctl_msg) : ("配置已保存，但重启失败：" + ctl_msg);
    return ok;
  }
  // 栈没在跑：点「应用负载设置」的意图就是让这套配置生效。
  // 只存不启会让人以为按钮没反应（页面上还写着「应用设置会重启整机」），
  // 这里直接把栈拉起来，让「应用」在运行/未运行两种情况下语义一致。
  std::string ctl_msg;
  const bool ok = proc_->control_stack("start", ctl_msg);
  message = ok
    ? ("配置已保存，" + ctl_msg + "（整机分步上电，约 60s 起全）")
    : ("配置已保存，但启动失败：" + ctl_msg);
  return ok;
}

std::string ProbeNode::modules_json() const
{
  const auto st = module_state();
  return json{
    {"ok", true},
    {"modules", json::parse(module_state_json(st))},
    {"stack_active", proc_->stack_active()},
    {"mapping_running", proc_->mapping_running()},
  }.dump();
}

// ---------------------------------------------------------------------------
// 健康看板
//
// 设计原则：**只看「最后一条数据什么时候到的」，不看进程在不在。**
//
// 为什么要这样：本车实际踩过三次「进程活着/节点存在，但功能全死」的坑，
// 每次都只能靠翻日志才能定位：
//   ① 语音节点压根没启动（/etc/default/cerberus 的 LAUNCH_ARGS 漏了
//      use_voice:=true，而 system.launch.py 里它的默认值是 false）。
//      网页上「整机栈 运行中」，现场「喊不醒」。 ← 本次要解决的首因
//   ② 相机崩在板子自带的 liborbbec.so::checkOniStatuCode 里，
//      launch 每 4s 拉起一次，systemctl 一直显示 active，但一帧图都没有。
//   ③ 雷达 turnOn 失败后以 0 干净退出（已修，但同类问题还会有）。
//
// 状态分四档，前端据此上色：
//   ok       数据新鲜（在 stale_after 内收到过）
//   idle     功能没启用，或者本来就不该一直发（如语音只在说话时有数据）
//   stale    曾经收到过，但已经超过 stale_after 秒没更新 → 多半是挂了
//   down     本次启动以来从未收到过 → 根本没起来
// ---------------------------------------------------------------------------
std::string ProbeNode::health_json() const
{
  const ModuleState st = read_module_state(modules_file_);
  const bool stack = proc_->stack_active();

  double h_scan = -1.0, h_cam = -1.0, h_det = -1.0, h_track = -1.0;
  double h_follow = -1.0, h_mode = -1.0, h_voice = -1.0, h_odom = -1.0;
  double h_voice_state = -1.0;
  std::string follow_state, voice_state;
  {
    std::lock_guard<std::mutex> lk(health_mutex_);
    h_scan = h_scan_;
    h_cam = h_cam_;
    h_det = h_det_;
    h_track = h_track_;
    h_follow = h_follow_;
    h_mode = h_mode_;
    h_voice = h_voice_;
    h_odom = h_odom_;
    h_voice_state = h_voice_state_;
    follow_state = follow_state_;
    voice_state = voice_state_;
  }

  const double now = wall_now();
  // 把「最后时刻」转成 age（秒）；从未收到给 null
  auto age = [now](double t) -> json {
      if (t < 0.0) {
        return nullptr;
      }
      return std::round((now - t) * 10.0) / 10.0;
    };
  // 已收到的数据是否还在容忍范围内
  auto fresh = [now](double t, double stale_after) -> bool {
      return t >= 0.0 && (now - t) <= stale_after;
    };

  // 单个模块的结论。in_use=false 时直接给 idle（不参与报警）。
  std::string stack_down_msg = "整机栈未运行";
  std::string not_enabled_msg = "未启用";

  // ---- 各个模块 ----
  // 容忍窗口按各自真实发布周期放大 10 倍以上，避免偶发抖动误报：
  //   /scan 8Hz → 3s；camera_info 27Hz → 3s；detections/tracks 12Hz → 3s；
  //   task/status 4Hz → 3s；mode/state 1Hz → 5s；odometry 25Hz → 3s

  json sensors = json::array();

  // 激光雷达
  {
    std::string s = "ok", msg = "";
    if (!st.use_lidar) {s = "idle"; msg = not_enabled_msg;}
    else if (!stack) {s = "down"; msg = stack_down_msg;}
    else if (!fresh(h_scan, 3.0)) {
      s = (h_scan < 0.0) ? "down" : "stale";
      msg = (h_scan < 0.0) ? "本次启动以来没收到过 /scan" : "超过 3 秒没有 /scan";
    }
    sensors.push_back(json{
        {"key", "lidar"}, {"name", "激光雷达"}, {"state", s},
        {"detail", msg}, {"age", age(h_scan)}, {"hz", hz("/scan")}});
  }
  // 相机
  {
    std::string s = "ok", msg = "";
    if (!st.use_camera) {s = "idle"; msg = not_enabled_msg;}
    else if (!stack) {s = "down"; msg = stack_down_msg;}
    else if (!fresh(h_cam, 3.0)) {
      s = (h_cam < 0.0) ? "down" : "stale";
      msg = (h_cam < 0.0) ? "相机没起来，或崩在打开设备阶段（查 liborbbec/OpenNI2）"
                          : "超过 3 秒没有 camera_info";
    }
    sensors.push_back(json{
        {"key", "camera"}, {"name", "相机"}, {"state", s},
        {"detail", msg}, {"age", age(h_cam)},
        {"hz", hz("/camera/color/image_raw")}});
  }
  // 视觉检测
  {
    std::string s = "ok", msg = "";
    if (!st.use_vision) {s = "idle"; msg = not_enabled_msg;}
    else if (!stack) {s = "down"; msg = stack_down_msg;}
    else if (!fresh(h_det, 3.0)) {
      s = (h_det < 0.0) ? "down" : "stale";
      msg = (h_det < 0.0) ? "vision_node 没输出检测框" : "超过 3 秒没有检测框";
    }
    sensors.push_back(json{
        {"key", "detect"}, {"name", "视觉检测"}, {"state", s},
        {"detail", msg}, {"age", age(h_det)}});
  }
  // 目标跟踪
  {
    std::string s = "ok", msg = "";
    if (!st.use_vision) {s = "idle"; msg = not_enabled_msg;}
    else if (!stack) {s = "down"; msg = stack_down_msg;}
    else if (!fresh(h_track, 3.0)) {
      s = (h_track < 0.0) ? "down" : "stale";
      msg = (h_track < 0.0) ? "byte_tracker 没输出轨迹" : "超过 3 秒没有轨迹";
    }
    sensors.push_back(json{
        {"key", "track"}, {"name", "目标跟踪"}, {"state", s},
        {"detail", msg}, {"age", age(h_track)}});
  }
  // 里程计：实车看 EKF 的 /odometry/filtered；仿真没有 robot_localization，
  // full.launch 用 /odom（真值或轮式）直接喂 SLAM/Nav2，这里在仿真模式下
  // 也认 /odom，避免健康页误报「里程计 down」。
  if (proc_->sim_mode()) {
    double odom_at = 0.0;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      odom_at = odom_at_;
    }
    if (odom_at > h_odom) {
      h_odom = odom_at;
    }
  }
  {
    std::string s = "ok", msg = "";
    if (!stack) {s = "down"; msg = stack_down_msg;}
    else if (!fresh(h_odom, 3.0)) {
      s = (h_odom < 0.0) ? "down" : "stale";
      if (proc_->sim_mode()) {
        msg = (h_odom < 0.0) ? "没收到 /odom" : "超过 3 秒没有 /odom";
      } else {
        msg = (h_odom < 0.0) ? "EKF 没输出 /odometry/filtered"
                             : "超过 3 秒没有融合里程计";
      }
    }
    sensors.push_back(json{
        {"key", "odom"}, {"name", "里程计"}, {"state", s},
        {"detail", msg}, {"age", age(h_odom)}});
  }
  // 导航（Nav2）—— 没有专门的心跳话题，用 stack + 里程计推断；
  // 真正的导航活性要看 /plan 与 /local_plan，但空闲时本来就不发，
  // 所以这里只报「是否启用」，不报死活，避免 idle 时误报。
  {
    std::string s = "ok", msg = "";
    if (!st.use_navigation) {s = "idle"; msg = not_enabled_msg;}
    else if (!stack) {s = "down"; msg = stack_down_msg;}
    else {msg = "已启用（空闲时无规划输出是正常的）";}
    sensors.push_back(json{
        {"key", "navigation"}, {"name", "导航"}, {"state", s},
        {"detail", msg}, {"age", nullptr}});
  }
  // 任务/模式仲裁
  {
    std::string s = "ok", msg = "";
    if (!stack) {s = "down"; msg = stack_down_msg;}
    else if (!fresh(h_mode, 5.0)) {
      s = (h_mode < 0.0) ? "down" : "stale";
      msg = (h_mode < 0.0) ? "mode_manager 没发 /cerberus/mode/state"
                           : "超过 5 秒没有模式状态";
    }
    sensors.push_back(json{
        {"key", "mode"}, {"name", "模式仲裁"}, {"state", s},
        {"detail", msg}, {"age", age(h_mode)}});
  }
  // 跟随状态机
  {
    std::string s = "ok", msg = follow_state;
    if (!stack) {s = "down"; msg = stack_down_msg;}
    else if (!fresh(h_follow, 3.0)) {
      s = (h_follow < 0.0) ? "down" : "stale";
      msg = (h_follow < 0.0) ? "follow_person 没发状态" : "超过 3 秒没有跟随状态";
    }
    sensors.push_back(json{
        {"key", "follow"}, {"name", "跟随"}, {"state", s},
        {"detail", msg}, {"age", age(h_follow)},
        {"value", follow_state}});
  }
  // ------------------------------------------------------------------
  // 语音：这一项最容易骗人，单独说明。
  //
  // 语音【没有周期性心跳】：
  //   /cerberus/voice/level  只有说话时才有（麦克风电平，每秒最多 5 次）
  //   /cerberus/voice/status 只在事件时发（awake/cmd/consult/idle）
  // 所以【不能用「多久没收到」判死活】，否则安静坐着就全红。
  //
  // 正确的判据是「节点在不在图里」。但 probe 进程和语音节点在同一个
  // domain，可以直接查 ROS 图：get_node_names() 能看到它。
  // 这也恰好覆盖了最要紧的场景 —— 语音节点压根没启动。
  // ------------------------------------------------------------------
  bool voice_node_present = false;
  {
    for (const auto & n : get_node_names()) {
      // 节点名形如 "/voice_control_node"
      if (n.find("voice_control_node") != std::string::npos) {
        voice_node_present = true;
        break;
      }
    }
  }
  {
    std::string s = "ok", msg;
    if (!voice_node_present) {
      // 关键提示：告诉人「为什么没有」以及「怎么弄」
      // 【P3】原为 s = stack ? "down" : "down"（两分支相同，疑似笔误）；
      // 栈在跑但语音节点不在 → down；栈没跑 → 同样 down，但文案用 stack_down_msg。
      s = "down";
      msg = stack
        ? "点右侧「开启语音」即可使用（不用重启整机）"
        : stack_down_msg;
    } else {
      msg = voice_state.empty()
        ? "节点在线（安静时没有数据是正常的；喊唤醒词试）"
        : ("状态：" + voice_state);
    }
    sensors.push_back(json{
        {"key", "voice"}, {"name", "语音"}, {"state", s},
        {"detail", msg},
        {"age", age(h_voice_state)},
        {"node_present", voice_node_present},
        {"can_start", !voice_node_present},
        {"value", voice_state},
        {"level_age", age(h_voice)}});
  }

  // 【P3】mode_state_ 由 on_mode 在订阅线程写、这里在 HTTP 线程读，
  // 必须持同一把 health_mutex_ 拷贝，否则 std::string 跨线程读属 UB。
  std::string mode_state_copy;
  {
    std::lock_guard<std::mutex> lk(health_mutex_);
    mode_state_copy = mode_state_;
  }
  // 汇总：只要有一个 down/stale 就整体不健康，前端顶栏据此变色。
  int n_down = 0, n_stale = 0, n_idle = 0;
  for (const auto & m : sensors) {
    const std::string s = m["state"].get<std::string>();
    if (s == "down") {++n_down;} else
    if (s == "stale") {++n_stale;} else
    if (s == "idle") {++n_idle;}
  }
  const char * overall = (n_down > 0) ? "down"
    : ((n_stale > 0) ? "stale" : "ok");

  return json{
    {"ok", true},
    {"overall", overall},
    {"stack_active", stack},
    {"counts", json{
        {"down", n_down}, {"stale", n_stale}, {"idle", n_idle},
        {"total", static_cast<int>(sensors.size())},
      }},
    {"modules", sensors},
    {"mode", mode_state_copy},
    {"now", std::round(now * 10.0) / 10.0},
  }.dump();
}

std::string ProbeNode::status_json() const
{
  const auto st = module_state();
  const double age = map_age();
  const auto sv = proc_->save_state();
  const bool mapping = proc_->mapping_running();

  json maps = json::array();
  for (const auto & m : list_maps(maps_dir_)) {
    json files = json::array();
    for (const auto & f : m.files) {
      files.push_back(f);
    }
    maps.push_back(json{
      {"name", m.name},
      {"files", files},
      {"has_grid", m.has_grid},
      {"has_posegraph", m.has_posegraph},
      {"mtime", m.mtime},
    });
  }

  // 探索状态直接透传（探索节点发的就是 JSON），额外补一个新鲜度。
  json explore = json(nullptr);
  {
    std::lock_guard<std::mutex> lk(mutex_);
    if (!explore_state_.empty()) {
      try {
        explore = json::parse(explore_state_);
        explore["age"] = std::round((wall_now() - explore_at_) * 10.0) / 10.0;
      } catch (const std::exception &) {
        explore = json(nullptr);
      }
    }
  }

  return json{
    {"ok", true},
    {"mapping_running", mapping},
    {"mapping_args", proc_->mapping_args()},
    {"stack_active", proc_->stack_active()},
    {"stack_unit", "cerberus-stack.service"},
    {"modules", json::parse(module_state_json(st))},
    {"tf2", tf_buffer_ != nullptr},
    {"maps", maps},
    {"explore", explore},
    {"save", json{
        {"running", sv.running},
        {"code", sv.code < 0 ? json(nullptr) : json(sv.code)},
        {"log", sv.log},
        {"age", sv.age < 0.0 ? json(nullptr) : json(sv.age)},
      }},
    {"map_age", age < 0.0 ? json(nullptr) : json(std::round(age * 10.0) / 10.0)},
  }.dump();
}

std::string ProbeNode::system_json() const
{
  auto names = get_node_names();
  std::sort(names.begin(), names.end());
  names.erase(std::unique(names.begin(), names.end()), names.end());

  const auto topics = get_topic_names_and_types();
  const auto services = get_service_names_and_types();
  const auto snap = snapshot();

  // 与 rclpy 的 Node.get_node_names() 对齐：它返回的是「节点名」，
  // 不含命名空间、也没有前导 "/"（rclcpp 的 get_node_names() 返回的是
  // 完整限定名 "/ns/name"）。这里取 basename，保持前端输出与 Python 版一致。
  json node_list = json::array();
  for (const auto & n : names) {
    const auto pos = n.rfind('/');
    const std::string base = (pos == std::string::npos) ? n : n.substr(pos + 1);
    if (base.empty() || base == "_") {
      continue;
    }
    // 注意：Python 版的过滤条件写的是 startswith('/ros_probe')，
    // 而它的名字本身不带 '/'，所以实际上并没有过滤掉 ros_probe。
    // 这里保持同样行为（不过滤），A/B 对比时节点清单才完全一致。
    node_list.push_back(base);
  }
  json topic_list = json::array();
  for (const auto & kv : topics) {
    json types = json::array();
    for (const auto & t : kv.second) {
      types.push_back(t);
    }
    const std::string & tn = kv.first;
    topic_list.push_back(json{
        {"name", (tn.empty() || tn[0] == '/') ? tn : ("/" + tn)},
        {"types", types}});
  }
  json service_list = json::array();
  for (const auto & kv : services) {
    const std::string & s = kv.first;
    service_list.push_back((s.empty() || s[0] == '/') ? s : ("/" + s));
  }

  json batt = nullptr;
  double batt_age = -1.0;
  if (snap.batt) {
    batt = json{
      {"voltage", snap.batt->voltage},
      {"percentage", snap.batt->percentage},
    };
    batt_age = wall_now() - snap.batt_at;
  }

  const double age = map_age();
  return json{
    {"node_count", node_list.size()},
    {"nodes", node_list},
    {"topic_count", topic_list.size()},
    {"topics", topic_list},
    {"service_count", service_list.size()},
    {"services", service_list},
    {"mode", snap.mode},
    {"battery", batt},
    {"battery_age", batt_age < 0.0 ? json(nullptr) : json(std::round(batt_age * 10.0) / 10.0)},
    {"rates", json{
        {"scan_hz", hz("/scan")},
        {"odom_hz", hz("/odom")},
        {"camera_hz", hz("/camera/color/image_raw")},
      }},
    {"mapping_running", proc_->mapping_running()},
    {"map_age", age < 0.0 ? json(nullptr) : json(std::round(age * 10.0) / 10.0)},
  }.dump();
}

std::string ProbeNode::map_png(int scale, bool draw_robot) const
{
  const auto snap = snapshot();
  const void * map_id =
    snap.map ? static_cast<const void *>(snap.map.get()) : nullptr;

  // 命中缓存就直接返回，省掉整张图的 RGB 转换 + PNG 编码。
  {
    std::lock_guard<std::mutex> lk(png_mutex_);
    if (png_cache_.valid && png_cache_.map_id == map_id &&
      png_cache_.scale == scale && png_cache_.draw_robot == draw_robot)
    {
      return png_cache_.png;
    }
  }

  std::string png;
  if (!snap.map) {
    RenderMeta meta;
    png = render_map_png(nav_msgs::msg::OccupancyGrid(), std::nullopt, scale, &meta);
  } else {
    // 车姿一律走 map 系。之前这里自带一套取姿逻辑，且 /odom 兜底时
    // 直接把 odom 坐标当 map 坐标画，SLAM 修正后标记会漂到地图外。
    std::optional<Pose2D> robot;
    if (draw_robot) {
      const bool fresh_odom = snap.odom && (wall_now() - snap.odom_at) < 3.0;
      const auto mp = lookup_map_base(
        tf_buffer_, fresh_odom ? &snap.odom->pose.pose : nullptr,
        proc_->mapping_running() && fresh_odom);
      if (mp) {
        robot = mp->pose;
      }
    }
    RenderMeta meta;
    png = render_map_png(*snap.map, robot, scale, &meta);
  }

  {
    std::lock_guard<std::mutex> lk(png_mutex_);
    png_cache_.map_id = map_id;
    png_cache_.scale = scale;
    png_cache_.draw_robot = draw_robot;
    png_cache_.png = png;
    png_cache_.valid = true;
  }
  return png;
}

std::string ProbeNode::map_meta_json() const
{
  const auto snap = snapshot();
  if (!snap.map) {
    return json{{"ok", true}, {"has_map", false}, {"map_seq", snap.map_seq}}.dump();
  }
  const auto & info = snap.map->info;
  // 点位分组要按"当前这张图"走，网页得知道图叫什么名字。
  // 定位模式下没有显式的"当前地图"概念（Nav2 载的 yaml 才是真相），
  // 这里取 maps 目录里最新的那张作为约定，与网页默认选中一致。
  std::string map_name;
  {
    const auto ms = list_maps(maps_dir_);
    if (!ms.empty()) {
      map_name = ms.front().name;
    }
  }
  json out{
    {"ok", true},
    {"has_map", true},
    {"map_name", map_name},
    {"width", static_cast<int>(info.width)},
    {"height", static_cast<int>(info.height)},
    {"resolution", info.resolution},
    {"origin_x", info.origin.position.x},
    {"origin_y", info.origin.position.y},
    // 前端靠它判断要不要重新拉 /map.png，不依赖 mapping_running 进程名
    {"map_seq", snap.map_seq},
  };

  // 车位姿与 /map.png 用同一套取姿逻辑，否则前端画的标记会和 PNG 错开。
  const bool fresh_odom = snap.odom && (wall_now() - snap.odom_at) < 3.0;
  const auto mp = lookup_map_base(
    tf_buffer_, fresh_odom ? &snap.odom->pose.pose : nullptr,
    proc_->mapping_running() && fresh_odom);
  if (mp) {
    constexpr double kRad2Deg = 180.0 / 3.14159265358979323846;
    out["robot"] = json{
      {"x", std::round(mp->pose.x * 100.0) / 100.0},
      {"y", std::round(mp->pose.y * 100.0) / 100.0},
      {"yaw_deg", std::round(mp->pose.yaw * kRad2Deg * 10.0) / 10.0},
    };
  } else {
    out["robot"] = nullptr;
  }
  return out.dump();
}

std::string ProbeNode::pose_json() const
{
  auto r2 = [](double v) {return std::round(v * 100.0) / 100.0;};
  auto r1 = [](double v) {return std::round(v * 10.0) / 10.0;};
  constexpr double kRad2Deg = 180.0 / 3.14159265358979323846;
  const auto snap = snapshot();
  const bool fresh_odom = snap.odom && (wall_now() - snap.odom_at) < 3.0;

  json pose = nullptr;
  const auto mp = lookup_map_base(
    tf_buffer_, fresh_odom ? &snap.odom->pose.pose : nullptr,
    proc_->mapping_running() && fresh_odom);
  if (mp) {
    pose = json{
      {"x", r2(mp->pose.x)},
      {"y", r2(mp->pose.y)},
      {"yaw_deg", r1(mp->pose.yaw * kRad2Deg)},
      {"frame", "map"},
      {"source", mp->from_odom ? "odom" : "tf"},
    };
  }

  json odom = nullptr;
  if (fresh_odom) {
    const auto & p = snap.odom->pose.pose.position;
    const auto & q = snap.odom->pose.pose.orientation;
    odom = json{
      {"x", r2(p.x)},
      {"y", r2(p.y)},
      {"yaw_deg", r1(std::atan2(
          2.0 * (q.w * q.z + q.x * q.y),
          1.0 - 2.0 * (q.y * q.y + q.z * q.z)) * kRad2Deg)},
      {"frame", "odom"},
    };
  }
  return json{{"ok", true}, {"pose", pose}, {"odom", odom}}.dump();
}

}  // namespace cerberus_probe_cpp
