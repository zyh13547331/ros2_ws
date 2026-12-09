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
  std::string ws_dir, std::string maps_dir, std::string save_script)
: rclcpp::Node("ros_probe")
{
  modules_file_ = std::move(modules_file);
  maps_dir_ = std::move(maps_dir);
  proc_ = std::make_unique<ProcessCtl>(
    std::move(stack_unit), std::move(ws_dir), std::move(save_script), restore_stack);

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
      tick("/scan");
    });

  // 超声波三路：车头前脸左前45/正前/右前45。底盘没接时不会回调，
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
      tick("/camera/color/image_raw");
    });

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
  std::lock_guard<std::mutex> lk(mutex_);
  odom_fused_ = m;
  odom_fused_at_ = wall_now();
}

Snapshot ProbeNode::snapshot() const
{
  std::lock_guard<std::mutex> lk(mutex_);
  Snapshot s;
  s.map = map_;
  s.map_at = map_at_;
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
    return json{{"ok", true}, {"has_map", false}}.dump();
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
