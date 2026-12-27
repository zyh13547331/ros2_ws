// 跟随节点本体：订阅装配 + 控制周期。
//
// 1:1 移植自 follow_person.py，但把测距、目标选择、安全、控速、搜索、
// Nav2 目标管理全部移到独立模块。本文件只负责「消息进来 -> 模块 -> 发出去」。
#include "cerberus_follow_cpp/follow_person_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>

#include <tf2/exceptions.h>
#include <tf2/time.h>

#include "cerberus_follow_cpp/util.hpp"

namespace cerberus_follow_cpp
{
namespace
{
// 单调时钟秒。用 steady_clock 而不是 ROS 时间：跟随的所有超时判断
// （检测年龄、雷达新鲜度、加速度积分）都是「过了多久」，与系统时间
// 是否被 NTP 调整无关。
double mono_s()
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

std::string lower_trim(const std::string & s)
{
  size_t b = 0;
  size_t e = s.size();
  while (b < e && std::isspace(static_cast<unsigned char>(s[b]))) {
    ++b;
  }
  while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) {
    --e;
  }
  std::string out = s.substr(b, e - b);
  for (auto & c : out) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return out;
}

bool contains_future(const std::string & text)
{
  std::string low;
  low.reserve(text.size());
  for (char c : text) {
    low.push_back(static_cast<char>(
      std::tolower(static_cast<unsigned char>(c))));
  }
  return low.find("future") != std::string::npos;
}
}  // namespace

FollowPersonNode::FollowPersonNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("follow_person", options)
{
  p_ = load_params(*this);

  // 相机已改为左右中线安装；若参数里还留着旧偏置相机的补偿值，
  // 会把「本来就对称」的方位角再拉偏，必须提醒一次。
  if (std::fabs(p_.bearing_offset) > 0.02 ||
    std::fabs(p_.distance_scale - 1.0) > 0.2)
  {
    RCLCPP_WARN(
      get_logger(),
      "单目标定值像旧偏置相机的补偿：bearing_offset=%+.3f rad、"
      "distance_scale=%.2f。相机已居中（y=0）且离地 135mm；"
      "未重新标定就建议复位为 0 / 1.0，否则会引入系统性偏差。",
      p_.bearing_offset, p_.distance_scale);
  }

  // ---- 模块配置 ----
  range_cfg_.camera_height = p_.camera_height;
  range_cfg_.distance_scale = p_.distance_scale;
  range_cfg_.bearing_offset = p_.bearing_offset;
  range_cfg_.min_distance = p_.min_distance;
  range_cfg_.max_distance = p_.max_distance;
  range_cfg_.depth_roi_top = p_.depth_roi_top;
  range_cfg_.depth_percentile = p_.depth_percentile;
  range_cfg_.depth_min = p_.depth_min;
  range_cfg_.depth_max = p_.depth_max;
  range_cfg_.depth_min_points = p_.depth_min_points;
  range_cfg_.depth_units = p_.depth_units;
  range_cfg_.use_depth = p_.use_depth;
  range_cfg_.max_scan_range = p_.max_scan_range;

  shape_cfg_.track_mm = p_.track_mm;
  shape_cfg_.wheel_limit_mmps = p_.wheel_limit;
  shape_cfg_.max_accel = p_.max_accel;
  shape_cfg_.max_decel = p_.max_decel;
  shape_cfg_.max_angular_accel = p_.max_angular_accel;
  shape_cfg_.control_rate = p_.control_rate;
  shape_cfg_.speed_ramp_min = p_.speed_ramp_min;
  shape_cfg_.speed_ramp_max = p_.speed_ramp_max;
  shape_cfg_.speed_ramp_exp = p_.speed_ramp_exp;

  ctrl_cfg_.max_linear = p_.max_linear;
  ctrl_cfg_.max_angular = p_.max_angular;
  ctrl_cfg_.angular_gain = p_.angular_gain;
  ctrl_cfg_.angular_deadband = p_.angular_deadband;
  ctrl_cfg_.turn_in_place_angle = p_.turn_in_place_angle;
  ctrl_cfg_.arc_steering = p_.arc_steering;
  ctrl_cfg_.arc_slowdown_span = p_.arc_slowdown_span;
  ctrl_cfg_.uncertain_timeout = p_.uncertain_timeout;
  ctrl_cfg_.uncertain_speed_scale = p_.uncertain_speed_scale;
  ctrl_cfg_.ground_speed_scale = p_.ground_speed_scale;
  ctrl_cfg_.detection_timeout = p_.detection_timeout;

  guard_cfg_.safety_arc = p_.safety_arc;
  guard_cfg_.safety_stop = p_.safety_stop;
  guard_cfg_.max_scan_range = p_.max_scan_range;
  guard_cfg_.scan_timeout = p_.scan_timeout;
  guard_cfg_.isolation.enabled = p_.safety_min_points > 1;
  guard_cfg_.isolation.min_beams = std::max(1, p_.safety_min_points);
  guard_cfg_.isolation.near_margin = p_.safety_near_margin;
  guard_cfg_.isolation.body_half_length = p_.safety_body_half_length;
  guard_cfg_.isolation.body_half_width = p_.safety_body_half_width;
  guard_cfg_.isolation.lidar_x = p_.safety_lidar_x;
  guard_cfg_.slow_margin = p_.slow_margin;
  guard_cfg_.obstacle_stop = p_.obstacle_stop;
  guard_cfg_.obstacle_slow = p_.obstacle_slow;
  guard_cfg_.obstacle_interval = p_.obstacle_interval;
  guard_cfg_.obstacle_check = p_.obstacle_check;
  guard_cfg_.obstacle.camera_height = p_.camera_height;
  guard_cfg_.obstacle.depth_min = p_.depth_min;
  guard_cfg_.obstacle.depth_max = p_.depth_max;
  guard_cfg_.obstacle.depth_units = p_.depth_units;
  guard_cfg_.obstacle.stride = p_.obstacle_stride;
  guard_cfg_.obstacle.ground_ratio = p_.obstacle_ground_ratio;
  guard_cfg_.obstacle.margin = p_.obstacle_margin;
  guard_cfg_.obstacle.min_points = p_.obstacle_min_points;
  guard_cfg_.obstacle.box_margin_px = p_.obstacle_box_margin_px;

  search_cfg_.enabled = p_.search_enabled;
  search_cfg_.angular = p_.search_angular;
  search_cfg_.duration = p_.search_duration;
  search_cfg_.direction = p_.search_direction;
  search_cfg_.clearance = p_.search_clearance;
  search_cfg_.follow_bearing = p_.search_follow_bearing;
  search_cfg_.bearing_gain = p_.search_bearing_gain;
  search_cfg_.restart_delay = p_.search_restart_delay;
  search_cfg_.max_angular = p_.max_angular;

  picker_.configure(p_.ema_alpha);
  shaper_.configure(shape_cfg_);
  guard_.configure(guard_cfg_);
  search_.configure(search_cfg_);

  // ---- TF ----
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(
    *tf_buffer_, this, false);

  // ---- 发布者 ----
  status_pub_ = create_publisher<cerberus_msgs::msg::TaskStatus>(
    p_.status_topic, 10);
  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(p_.cmd_vel_topic, 10);

  // ---- Nav2 目标管理 ----
  if (p_.use_nav2) {
    Nav2GoalConfig nc;
    nc.goal_update_distance = p_.goal_update_distance;
    nc.goal_update_interval = p_.goal_update_interval;
    nc.goal_retry_interval = p_.goal_retry_interval;
    nc.follow_distance = p_.follow_distance;
    nc.goal_min_advance = p_.goal_min_advance;
    nc.global_frame = p_.global_frame;
    nav2_ = std::make_unique<Nav2GoalClient>(
      this, p_.navigate_to_pose_action, nc,
      [this]() {publish_velocity(0.0, 0.0);});
  }

  // ---- 订阅 ----
  // 每个订阅的 handle 都必须存下来：rclcpp 的 Node 只持 weak_ptr，
  // 局部变量一析构订阅就没了（表现为「话题在但收不到」）。
  subs_.push_back(create_subscription<cerberus_msgs::msg::DetectionArray>(
    p_.detections_topic, 10,
    [this](const cerberus_msgs::msg::DetectionArray::SharedPtr m) {
      on_detections(m);
    }));
  subs_.push_back(create_subscription<cerberus_msgs::msg::DetectionArray>(
    p_.tracks_topic, 10,
    [this](const cerberus_msgs::msg::DetectionArray::SharedPtr m) {
      on_tracks(m);
    }));
  subs_.push_back(create_subscription<sensor_msgs::msg::CameraInfo>(
    p_.camera_info_topic, 10,
    [this](const sensor_msgs::msg::CameraInfo::SharedPtr m) {
      on_camera_info(m);
    }));
  // ydlidar 用 SensorDataQoS 发布 /scan；保持 BEST_EFFORT 才能兼容。
  subs_.push_back(create_subscription<sensor_msgs::msg::LaserScan>(
    p_.scan_topic, rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::LaserScan::SharedPtr m) {on_scan(m);}));

  // 深度图 614KB/帧 @10Hz，用 BEST_EFFORT：
  //   1) 不要求 DDS 重传，丢一帧完全无所谓（下一帧 100ms 后到）；
  //   2) BEST_EFFORT 订阅者能匹配 RELIABLE 和 BEST_EFFORT 两种发布者，
  //      以后把驱动的 depth_qos 改成 sensor_data 也不会断。
  rclcpp::QoS depth_qos(rclcpp::KeepLast(1));
  depth_qos.best_effort();
  subs_.push_back(create_subscription<sensor_msgs::msg::Image>(
    p_.depth_topic, depth_qos,
    [this](const sensor_msgs::msg::Image::SharedPtr m) {on_depth(m);}));

  subs_.push_back(create_subscription<std_msgs::msg::String>(
    p_.mode_state_topic, 10,
    [this](const std_msgs::msg::String::SharedPtr m) {on_mode(m);}));
  subs_.push_back(create_subscription<std_msgs::msg::String>(
    p_.nav_cancel_topic, 10,
    [this](const std_msgs::msg::String::SharedPtr m) {on_nav_cancel(m);}));

  // Nav2 模式下订阅平滑后的速度，按目标距离限幅后再转发
  if (p_.use_nav2) {
    subs_.push_back(create_subscription<geometry_msgs::msg::Twist>(
      p_.nav_cmd_vel_topic, 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr m) {on_nav_cmd(m);}));
  }

  // ---- 定时器 ----
  tick_timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / std::max(p_.control_rate, 1.0)),
    [this]() {tick();});
  status_timer_ = create_wall_timer(
    std::chrono::milliseconds(250), [this]() {publish_status();});

  const std::string mode_desc = p_.use_nav2
    ? ("Nav2 action=" + p_.navigate_to_pose_action +
      "，目标坐标系=" + p_.global_frame)
    : ("局部跟随（不需要地图/定位），输出 " + p_.cmd_vel_topic);
  RCLCPP_INFO(
    get_logger(), "跟随节点已就绪：保持 %.2fm，%s；等待模式切到 follow",
    p_.follow_distance, mode_desc.c_str());
}

FollowPersonNode::~FollowPersonNode()
{
  if (tf_listener_) {
    // TransformListener 析构时会等自己的线程退出；显式 reset 避免
    // 与 node 基类析构的顺序问题。
    tf_listener_.reset();
  }
}

const char * FollowPersonNode::source_name() const
{
  return to_string(source_);
}

// ---------- 输入回调 ----------

void FollowPersonNode::on_mode(const std_msgs::msg::String::SharedPtr msg)
{
  const std::string mode = lower_trim(msg->data);
  const bool was_active = active_;
  active_ = (mode == "follow");
  if (active_ != was_active) {
    if (active_) {
      RCLCPP_INFO(get_logger(), "跟随已启用");
      picker_.reset();
      tracks_stamp_ = -1e9;
      has_last_det_ = false;
      target_transform_error_.clear();
      has_last_bearing_ = false;
      bearing_rate_ = 0.0;
      search_.stop();
      guard_.reset_cache();
    } else {
      RCLCPP_INFO(get_logger(), "跟随已停用（模式=%s）", mode.c_str());
      cancel_navigation(true);
      // 停车已经在这里做完了，tick() 不必再每拍发零速（见 tick 里的注释）。
      // 置位后 tick 只需补一次 Idle 状态字。
      idle_settled_ = false;
    }
  }
  if (nav2_) {
    nav2_->set_active(active_);
  }
}

void FollowPersonNode::on_nav_cancel(const std_msgs::msg::String::SharedPtr msg)
{
  // 上层要求撤销导航目标（模式切换、远程取消等）。
  //
  // mode_manager 只转发速度、不持有 action goal handle，无法自己 cancel；
  // 它广播撤销通知，由持有者撤销自己的目标，避免模式切走后
  // Nav2 行为树继续执行旧目标。
  const std::string reason = lower_trim(msg->data).empty()
    ? std::string("未说明原因") : msg->data;
  RCLCPP_INFO(
    get_logger(), "收到导航撤销通知（%s），取消当前目标", reason.c_str());
  cancel_navigation(true);
  reporter_.clear_blocked();
}

void FollowPersonNode::on_camera_info(
  const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  // ROS 2 的 CameraInfo 没有 fx/fy/cx/cy 属性，内参在 K 矩阵里：
  //   k[0]=fx  k[4]=fy  k[2]=cx  k[5]=cy
  const Intrinsics in{msg->k[0], msg->k[4], msg->k[2], msg->k[5]};
  if (!in.valid()) {
    // 有些驱动在开流初期会发一条全 0 的 camera_info
    return;
  }
  camera_frame_ = msg->header.frame_id;
  if (intr_ != in) {
    intr_ = in;
    RCLCPP_INFO(
      get_logger(), "相机内参已获取: fx=%.1f fy=%.1f cx=%.1f cy=%.1f "
      "(%ux%u, frame=%s)",
      in.fx, in.fy, in.cx, in.cy, msg->width, msg->height,
      camera_frame_.c_str());
  }
}

void FollowPersonNode::on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  // 非跟随模式不做三角函数预算：雷达 8.5Hz，每帧预计算 cos/sin 是白烧。
  // 切回 follow 后下一帧就恢复，不影响判障新鲜度。
  if (!active_) {
    return;
  }
  if (msg->angle_increment <= 0.0f || msg->ranges.empty()) {
    return;
  }
  scan_.assign(
    msg->ranges, msg->angle_min, msg->angle_increment, msg->range_max);
  scan_.set_stamp(mono_s());
}

void FollowPersonNode::on_depth(const sensor_msgs::msg::Image::SharedPtr msg)
{
  if (!p_.use_depth) {
    return;
  }
  // 非跟随模式不缓存深度。深度是 640x480 16UC1、~614KB/帧@10Hz，
  // 光是把 CDR 还原成 Image 就要拷 6MB/s；idle 时这份拷贝纯属浪费。
  // 切回 follow 后 0.1s 内就有新帧，depth_stamp 的时效判断会自然过滤旧数据。
  if (!active_) {
    return;
  }
  DepthFrame::Encoding enc;
  if (msg->encoding == "16UC1" || msg->encoding == "mono16") {
    enc = DepthFrame::Encoding::U16;
  } else if (msg->encoding == "32FC1") {
    enc = DepthFrame::Encoding::F32;
  } else {
    // 其他编码（如 16UC1;compressed）不处理，宁可不工作也不能乱算
    return;
  }
  DepthFrame frame;
  if (!frame.assign(
      enc, static_cast<int>(msg->width), static_cast<int>(msg->height),
      msg->step, msg->data.data(), msg->data.size()))
  {
    // 数据长度和尺寸对不上：只警告一次，避免 10Hz 刷屏
    if (!depth_warned_) {
      depth_warned_ = true;
      RCLCPP_WARN(
        get_logger(),
        "深度图解析失败（encoding=%s, %ux%u, step=%u, bytes=%zu）",
        msg->encoding.c_str(), msg->width, msg->height, msg->step,
        msg->data.size());
    }
    return;
  }
  // 保留消息本身：DepthFrame 只是视图，内存由这条消息持有。
  depth_msg_ = msg;
  depth_ = frame;
  if (depth_stamp_ == 0.0) {
    RCLCPP_INFO(
      get_logger(), "深度图已就绪：%s %ux%u",
      msg->encoding.c_str(), msg->width, msg->height);
  }
  depth_stamp_ = mono_s();
}

void FollowPersonNode::on_tracks(
  const cerberus_msgs::msg::DetectionArray::SharedPtr msg)
{
  // 带 track_id 的检测优先：同一目标靠 ID 锁定，不靠位置推断。
  tracks_stamp_ = mono_s();
  handle_detections(msg, true);
}

void FollowPersonNode::on_detections(
  const cerberus_msgs::msg::DetectionArray::SharedPtr msg)
{
  handle_detections(msg, false);
}

void FollowPersonNode::handle_detections(
  const cerberus_msgs::msg::DetectionArray::SharedPtr & msg, bool from_tracks)
{
  // 【2026-12-11 降载】非 follow 模式直接返回。
  //
  // 原来没有这一条：检测/跟踪节点一在跑（12Hz），本节点就【每一帧】都要
  //   - 遍历全部检测框筛 person
  //   - 挑目标、算投影、查 camera->base 的 TF
  //   - 更新 bearing 变化率、喂 picker_
  // 而这些结果在非 follow 模式下没人消费（tick() 第一步就 return）。
  // 实测 idle 下 follow_person 仍占 12.5% CPU，绝大部分就在这里。
  // 深度图同理（on_depth 已有 active_ 判断，不受影响）。
  // 切回 follow 后下一帧就恢复，first-frame 延迟 <100ms，不影响判障。
  if (!active_) {
    return;
  }
  if (!from_tracks && mono_s() - tracks_stamp_ <= p_.tracks_timeout) {
    // 跟踪节点在跑，无 ID 的原始检测是重复信息，忽略它
    return;
  }
  if (!intr_.valid()) {
    return;
  }

  const std::string want = lower_trim(p_.target_class);
  std::vector<Candidate> persons;
  persons.reserve(msg->detections.size());
  for (const auto & d : msg->detections) {
    if (lower_trim(d.class_name) != want) {
      continue;
    }
    if (d.confidence < p_.min_confidence) {
      continue;
    }
    Candidate c;
    c.box.x_min = d.x_min;
    c.box.y_min = d.y_min;
    c.box.x_max = d.x_max;
    c.box.y_max = d.y_max;
    c.confidence = d.confidence;
    c.track_id = d.track_id;
    persons.push_back(c);
  }
  if (persons.empty()) {
    // 不在这儿清空目标：单帧漏检很常见（人转身、被椅子挡一下），
    // 让 tick() 用 lost_timeout 判断，能容忍短暂丢帧
    return;
  }

  const Candidate * best = picker_.pick(
    persons.data(), static_cast<int>(persons.size()), intr_.cx);
  if (best == nullptr) {
    return;
  }
  if (const uint32_t switched = picker_.take_track_switch()) {
    RCLCPP_INFO(
      get_logger(), "跟随目标锁定为 track_id=%u", switched);
  }
  // 记下这一帧的框，非地面障碍检测要用它剔除「跟随对象自己的腿」
  last_det_ = best->box;
  has_last_det_ = true;

  // 深度帧过期就当作没有：宁可退回单目，也不能用 3 秒前的人位置
  const DepthFrame no_depth;
  const bool depth_ok =
    p_.use_depth && !depth_.empty() &&
    (mono_s() - depth_stamp_ <= p_.depth_timeout);
  const Measurement m = project(
    intr_, best->box, depth_ok ? depth_ : no_depth, range_cfg_);
  if (!m.ok) {
    return;
  }
  if (camera_frame_.empty()) {
    target_transform_error_ = "CameraInfo 缺少 frame_id";
    return;
  }

  double map_x = std::numeric_limits<double>::quiet_NaN();
  double map_y = std::numeric_limits<double>::quiet_NaN();
  if (p_.use_nav2) {
    // 只有交给 Nav2 才需要 map 系坐标，也就才需要全局地图与定位。
    // 局部跟随的距离/方位在相机系里已经算完，不需要任何 map 变换。
    Transform3 tf;
    if (!lookup_camera_transform(msg->header.stamp, tf)) {
      return;
    }
    const Vec3 tgt = transform_point(
      Vec3{m.point[0], m.point[1], m.point[2]}, tf);
    map_x = tgt.x;
    map_y = tgt.y;
    tf_warned_ = false;
    target_transform_error_.clear();
  }

  source_ = m.source;
  reporter_.count_source(source_name());

  const double now = mono_s();
  // 记录方位线索。丢人之后视野里什么都没有，只剩这个能说明人往哪边走了。
  // 用（未平滑的）bearing 差分估角速度：人快速侧移时这个值能到 1 rad/s
  // 以上，正是搜索时该往那边快转的依据。
  if (has_last_bearing_) {
    const double dt = now - last_bearing_at_;
    if (dt > 0.02 && dt < 1.0) {
      const double rate = (m.bearing - last_bearing_) / dt;
      // 一阶低通：单帧检测抖动（框跳几像素）不该被当成真实侧移
      bearing_rate_ += 0.4 * (rate - bearing_rate_);
    }
  }
  last_bearing_ = m.bearing;
  last_bearing_at_ = now;
  has_last_bearing_ = true;

  picker_.update(m, map_x, map_y, now);

  // 重新看到人：结束搜索旋转，重置累计时长
  search_.stop();
}

bool FollowPersonNode::lookup_camera_transform(
  const builtin_interfaces::msg::Time & stamp, Transform3 & out)
{
  // 为什么不直接 lookup(global, camera, stamp)：
  // 检测消息的 header.stamp 是【图像采集时刻】，实测到达 follow_person 时
  // 已经滞后 190~290ms（MJPEG 解码 + NPU 推理 + 后处理 + DDS）。
  // 而 EKF 的 odom->base_footprint 是 20Hz（周期 50ms），实测相邻帧间隔
  // p50=47ms、p99=102ms、最大 117ms。一旦「检测 stamp」晚于「TF 缓冲区里
  // 最新的时刻」，tf2 立刻抛 extrapolation into the future，这一帧目标
  // 整个丢掉 —— 表现出来就是跟随一顿一顿。而差 118ms 本身在物理上
  // 无关紧要：这段时间车最多走 0.50m/s × 0.118s ≈ 5.9cm。
  //
  // 策略：
  //   1. 先按精确 stamp 查（正常情况，最准）；
  //   2. 若属于「要查的时刻比最新数据还新」（外插），退到最新可用时刻；
  //   3. 其它错误（frame 不存在、链断了）不猜测，原样上报。
  auto fill = [&out](const geometry_msgs::msg::TransformStamped & t) {
      out.rotation.x = t.transform.rotation.x;
      out.rotation.y = t.transform.rotation.y;
      out.rotation.z = t.transform.rotation.z;
      out.rotation.w = t.transform.rotation.w;
      out.translation.x = t.transform.translation.x;
      out.translation.y = t.transform.translation.y;
      out.translation.z = t.transform.translation.z;
    };

  std::string text;
  try {
    const auto t = tf_buffer_->lookupTransform(
      p_.global_frame, camera_frame_, rclcpp::Time(stamp));
    fill(t);
    return true;
  } catch (const tf2::TransformException & e) {
    text = e.what();
  }

  if (!contains_future(text)) {
    target_transform_error_ = text;
    if (!tf_warned_) {
      tf_warned_ = true;
      RCLCPP_WARN(
        get_logger(), "无法将相机目标变换到 %s：%s",
        p_.global_frame.c_str(), text.c_str());
    }
    return false;
  }

  // 外插：用最新可用时刻再查一次（TimePointZero = 「取最新」）
  try {
    const auto t = tf_buffer_->lookupTransform(
      p_.global_frame, camera_frame_, tf2::TimePointZero);
    fill(t);
  } catch (const tf2::TransformException & e) {
    target_transform_error_ = e.what();
    if (!tf_warned_) {
      tf_warned_ = true;
      RCLCPP_WARN(
        get_logger(), "无法将相机目标变换到 %s：%s",
        p_.global_frame.c_str(), e.what());
    }
    return false;
  }

  // 只提示一次：这是高频路径，10~20Hz 刷屏会把其它日志洗掉。
  // 转折点在于它不再丢帧 —— 所以没必要按「错误」反复报警。
  ++future_clamp_count_;
  if (future_clamp_count_ == 1) {
    RCLCPP_INFO(
      get_logger(),
      "检测时间戳略超前于 TF（图像采集时刻 vs EKF 最新帧），"
      "已改用最新可用变换；这不影响跟随（差 <150ms ≈ 3cm）");
  }
  return true;
}

bool FollowPersonNode::lookup_robot_transform(Transform3 & out)
{
  try {
    const auto t = tf_buffer_->lookupTransform(
      p_.global_frame, p_.base_frame, tf2::TimePointZero);
    out.rotation.x = t.transform.rotation.x;
    out.rotation.y = t.transform.rotation.y;
    out.rotation.z = t.transform.rotation.z;
    out.rotation.w = t.transform.rotation.w;
    out.translation.x = t.transform.translation.x;
    out.translation.y = t.transform.translation.y;
    out.translation.z = t.transform.translation.z;
    return true;
  } catch (const tf2::TransformException & e) {
    set_state(
      FollowState::NoLocalization,
      std::string("无法获取 ") + p_.global_frame + " -> " + p_.base_frame +
      " TF：" + e.what());
    return false;
  }
}

void FollowPersonNode::on_nav_cmd(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  nav_v_ = msg->linear.x;
  nav_w_ = msg->angular.z;
  nav_stamp_ = mono_s();
}

// ---------- 输出 ----------

void FollowPersonNode::publish_velocity(double linear, double angular)
{
  // 关机路径：rclcpp 的 context 可能在析构期间已失效，此时 publish 会抛。
  // context 没了就直接不发了（车反正要停）。
  if (!rclcpp::ok()) {
    return;
  }
  geometry_msgs::msg::Twist msg;
  msg.linear.x = linear;
  msg.angular.z = angular;
  cmd_pub_->publish(msg);
  // 零速不走斜率限制：安全优先，立即停。
  if (linear == 0.0 && angular == 0.0) {
    shaper_.reset_velocity();
  }
}

void FollowPersonNode::set_state(FollowState s, const std::string & detail)
{
  if (reporter_.set(s, detail)) {
    RCLCPP_INFO(
      get_logger(), "跟随状态 -> %s（%s）", to_string(s), detail.c_str());
    publish_status();
  }
}

void FollowPersonNode::publish_status()
{
  cerberus_msgs::msg::TaskStatus msg;
  msg.header.stamp = now();
  msg.header.frame_id = "follow";
  msg.state = to_string(reporter_.state());
  msg.progress = 0.0f;
  msg.message = reporter_.detail();
  status_pub_->publish(msg);

  // 每 30s 报一次测距来源构成。现场最常问的两个问题：
  //   「深度到底工作没？」 -> 看 depth 占比
  //   「为什么距离总跳？」 -> 若 ground 占比高，说明深度大面积不可用，
  //                          而单目在远处本来就不准
  double share = 0.0;
  int depth_n = 0;
  int ground_n = 0;
  if (reporter_.take_source_report(mono_s(), share, depth_n, ground_n)) {
    RCLCPP_INFO(
      get_logger(),
      "测距来源统计（近 30s）：深度 %d 帧 / 单目 %d 帧"
      "（共 %d 帧，深度占比 %.0f%%）",
      depth_n, ground_n, depth_n + ground_n, 100.0 * share);
  }
}

void FollowPersonNode::cancel_navigation(bool stop)
{
  if (nav2_) {
    nav2_->cancel(stop);
  } else if (stop) {
    // 局部模式没有 Nav2 目标可撤，但仍要停车：不能用车载旧速度继续走。
    publish_velocity(0.0, 0.0);
  }
}

void FollowPersonNode::shutdown_follow()
{
  active_ = false;
  if (nav2_) {
    nav2_->set_active(false);
    nav2_->cancel(true);
  }
  publish_velocity(0.0, 0.0);
}

// ---------- 控制周期 ----------

void FollowPersonNode::tick()
{
  if (!active_) {
    // 【2026-12-11 降载】只在「刚停用」那一拍做一次收尾。
    //
    // 原来每个 20Hz 周期都调 cancel_navigation(true)，它会 publish_velocity(0,0)
    // → 20Hz 往 cmd_vel_follow 发零速。而 mode_manager 在当前模式不是 follow
    // 时会把这条话题当「非激活源」丢弃（还会计数），底盘也收不到，纯 DDS 开销。
    // 真正的停车已经由 on_mode() 的 cancel_navigation(true) 做了，这里只需要
    // 补一次状态字（Idle），之后整个 tick 直接返回。
    if (!idle_settled_) {
      idle_settled_ = true;
      cancel_navigation(true);
      set_state(FollowState::Idle, "模式不是 follow");
    }
    return;
  }
  idle_settled_ = false;

  if (!intr_.valid() || camera_frame_.empty()) {
    cancel_navigation(true);
    set_state(
      FollowState::NoCamera,
      "等 /camera/color/camera_info（相机没起？）");
    return;
  }

  const double now = mono_s();
  if (!picker_.has_target()) {
    cancel_navigation(true);
    if (!target_transform_error_.empty()) {
      set_state(FollowState::NoTf, target_transform_error_);
    } else {
      set_state(FollowState::Searching, "还没看到有效的人体检测");
    }
    return;
  }

  const TargetState & tgt = picker_.target();
  const double dist = tgt.dist;
  const double bearing = tgt.bearing;
  const double age = now - tgt.stamp;

  if (age > p_.lost_timeout) {
    // 丢了人不能只干等着：先撤销 Nav2 目标（有的话），再原地转圈找人。
    // 两种模式都这么做 —— 速度出口本来就是 cmd_vel_topic，
    // 转圈不需要 Nav2 参与。
    // stop=false：这里不能发 0 速，否则 last_w 被清零，紧接着
    // search_rotate 每帧只能加速 0.15rad/s，转不满一圈。
    cancel_navigation(false);
    search_rotate();
    return;
  }

  if (dist < p_.min_distance || dist > p_.max_distance) {
    cancel_navigation(true);
    set_state(
      FollowState::Rejected,
      "测距 " + std::to_string(dist) + "m 超范围，丢弃");
    return;
  }

  bool has_front = false;
  bool fresh = false;
  double front = 0.0;
  guard_.front_clearance(scan_, now, has_front, front, fresh);
  if (!fresh) {
    cancel_navigation(true);
    if (!scan_warned_) {
      scan_warned_ = true;
      RCLCPP_ERROR(
        get_logger(),
        "激光超过 %.1fs 未更新，已取消跟随导航；恢复雷达数据后才会继续",
        p_.scan_timeout);
    }
    set_state(FollowState::NoScan, "雷达数据过期，导航已取消");
    return;
  }
  if (scan_warned_) {
    scan_warned_ = false;
    RCLCPP_INFO(get_logger(), "激光已恢复，允许继续跟随");
  }

  if (has_front && front < p_.safety_stop) {
    cancel_navigation(true);
    char buf[128];
    std::snprintf(
      buf, sizeof(buf), "%.2fm，小于安全距离 %.2fm",
      front, p_.safety_stop);
    double held = 0.0;
    const bool escalated = reporter_.blocked_persist(now, p_.safe_stop_hold, held);
    if (escalated) {
      set_state(
        FollowState::SafeStop,
        std::string("障碍 ") + buf + "，已停车持续监测，障碍解除后自动恢复");
    } else {
      set_state(
        FollowState::Blocked, std::string("障碍 ") + buf + "，已停车；导航已取消");
    }
    return;
  }

  const BoxPx * det = has_last_det_ ? &last_det_ : nullptr;
  if (!p_.use_nav2) {
    direct_follow(dist, bearing, age, det);
    return;
  }

  // 到这里说明前方没有近障；局部模式由 direct_follow 自己复位，
  // 这里不能提前复位，否则每周期都从 0 重新计时，safe_stop 永不触发。
  reporter_.clear_blocked();

  if (!nav2_ || !nav2_->server_ready()) {
    cancel_navigation(true);
    set_state(
      FollowState::WaitingNav2,
      "等待 Nav2 action server " + p_.navigate_to_pose_action);
    return;
  }

  Transform3 robot_tf;
  if (!lookup_robot_transform(robot_tf)) {
    cancel_navigation(true);
    return;
  }

  const GoalPose goal = make_goal(
    robot_tf.translation.x, robot_tf.translation.y,
    tgt.map_x, tgt.map_y, p_.follow_distance, p_.goal_min_advance);

  char detail[192];
  std::snprintf(
    detail, sizeof(detail), "d=%.2fm(%s) b=%+.2frad target=%.2fm",
    dist, source_name(), bearing, goal.distance);

  if (!goal.valid) {
    cancel_navigation(true);
    set_state(FollowState::Following, std::string(detail) + "，保持距离");
    return;
  }

  nav2_->request(
    robot_tf.translation.x, robot_tf.translation.y, tgt.map_x, tgt.map_y);
  // 目标点交给 Nav2，但实际速度按距离限幅后再转发（速度曲线仍归视觉）
  double shaped_scale = (source_ == RangeSource::Ground)
    ? p_.ground_speed_scale : 1.0;
  const bool uncertain = age > p_.uncertain_timeout;
  if (uncertain) {
    shaped_scale *= p_.uncertain_speed_scale;
  }
  publish_shaped(dist, shaped_scale);
  set_state(
    uncertain ? FollowState::Uncertain : FollowState::Following,
    std::string(detail) + "，Nav2 规划跟随路径");
}

void FollowPersonNode::direct_follow(
  double dist, double bearing, double age, const BoxPx * last_det)
{
  // 只用局部信息控速：不需要 /map，也不需要 map->base_footprint 定位。
  // 横向靠方位误差转向，纵向靠距离误差前进；任何一项不安全就发 0。
  const double now = mono_s();
  const bool fresh = scan_.fresh(now, scan_.stamp(), p_.scan_timeout);
  // 【CT-8】深度守卫必须校验深度帧时效（与测距路径一致）：
  // 深度流中断后若最后一帧有近障，旧实现会永久 SafeStop 不恢复。
  const bool depth_fresh =
    p_.use_depth && !depth_.empty() && depth_stamp_ > 0.0 &&
    (now - depth_stamp_ <= p_.depth_timeout);
  const GuardResult guard = guard_.evaluate(
    scan_, depth_, intr_, last_det, bearing, now, fresh, depth_fresh);

  if (guard.blocked) {
    publish_velocity(0.0, 0.0);
    char ref_text[64];
    if (guard.has_ref) {
      std::snprintf(ref_text, sizeof(ref_text), "%.2fm", guard.ref);
    } else {
      std::snprintf(ref_text, sizeof(ref_text), "过近");
    }
    double held = 0.0;
    const bool escalated = reporter_.blocked_persist(now, p_.safe_stop_hold, held);
    char detail[192];
    if (escalated) {
      std::snprintf(
        detail, sizeof(detail),
        "障碍 %s 持续 %.1fs，已停车持续监测，障碍解除后自动恢复",
        ref_text, held);
      set_state(FollowState::SafeStop, detail);
    } else {
      std::snprintf(detail, sizeof(detail), "障碍 %s，已停车", ref_text);
      set_state(FollowState::Blocked, detail);
    }
    return;
  }
  reporter_.clear_blocked();

  const double ramp = shaper_.ramp_ratio(dist);
  const ControlCommand cmd = compute_direct(
    dist, bearing, age, source_ == RangeSource::Ground,
    ramp, guard.scale, ctrl_cfg_);
  if (cmd.stale) {
    publish_velocity(0.0, 0.0);
    char detail[128];
    std::snprintf(detail, sizeof(detail), "%.1fs 没有新检测，已停车", age);
    set_state(FollowState::TargetStale, detail);
    return;
  }

  double linear = cmd.linear;
  double angular = cmd.angular;
  shaper_.desaturate(linear, angular);
  shaper_.slew(linear, angular, now);
  publish_velocity(linear, angular);

  char detail[192];
  std::snprintf(
    detail, sizeof(detail), "d=%.2fm(%s) b=%+.2frad v=%.2f w=%+.2f",
    dist, source_name(), bearing, linear, angular);
  const FollowState state = cmd.uncertain
    ? FollowState::Uncertain : FollowState::Following;
  if (linear <= 0.0 && std::fabs(angular) <= 0.0) {
    set_state(state, std::string(detail) + "，距离已在范围内");
  } else {
    set_state(state, std::string(detail) + "，局部跟随中");
  }
}

void FollowPersonNode::publish_shaped(double dist, double scale)
{
  // 把 Nav2 速度按「人距我多远」限幅后发出去。
  const double now = mono_s();
  if (now - nav_stamp_ > p_.nav_cmd_timeout) {
    // Nav2 没有新速度（目标已完成/规划失败）→ 必须归零，
    // 不能拿最后一帧的速度继续走
    publish_velocity(0.0, 0.0);
    return;
  }
  const double ramp = shaper_.ramp_ratio(dist);
  double v = shaped_linear(nav_v_, dist, ramp, scale, ctrl_cfg_);
  double w = clamp(nav_w_, -p_.max_angular, p_.max_angular);
  shaper_.desaturate(v, w);
  shaper_.slew(v, w, now);
  publish_velocity(v, w);
}

void FollowPersonNode::search_rotate()
{
  // 目标丢失后在原地缓慢旋转找人（默认转满约一圈）。
  //
  // 旋转比平移安全得多：车身不动，只需要确保四周有余量。
  // 累计转满 search_duration 秒或四周不够空就停下；一轮走完后
  // 冷却 search_restart_delay 秒会自动开始下一轮（0 = 不自动重试），
  // 全程不需要人工介入。
  //
  // 计时只累计「真正在转」的时间：被障碍挡住或雷达过期时不计，
  // 否则人刚走开挡住几秒就把预算耗光，之后原地不动再也不转。
  if (!p_.search_enabled) {
    publish_velocity(0.0, 0.0);
    set_state(FollowState::TargetLost, "目标丢失，搜索旋转已关闭");
    return;
  }
  const double now = mono_s();
  const bool fresh = scan_.fresh(now, scan_.stamp(), p_.scan_timeout);
  if (!fresh) {
    publish_velocity(0.0, 0.0);
    set_state(FollowState::NoScan, "雷达数据过期，不旋转搜索");
    return;
  }
  if (!search_.active()) {
    search_.begin(bearing_rate_, has_last_bearing_, last_bearing_);
  }
  if (search_.exhausted()) {
    publish_velocity(0.0, 0.0);
    if (search_.should_restart(now)) {
      // 一轮没找到：冷却后自动再搜一轮，不依赖人工介入
      search_.stop();
      set_state(FollowState::SearchingPerson, "上一轮搜索结束，开始新一轮搜索");
    } else {
      char detail[192];
      std::snprintf(
        detail, sizeof(detail),
        "已搜索 %.0fs 仍未找到人，%.0fs 后自动再搜",
        search_.elapsed(), p_.search_restart_delay);
      set_state(FollowState::TargetLost, detail);
    }
    return;
  }

  double clearance = 0.0;
  const bool has_clearance = guard_.min_clearance(scan_, clearance);
  if (has_clearance && clearance < p_.search_clearance) {
    publish_velocity(0.0, 0.0);
    // 被挡住的时间不计入预算，人一走开就能接着转
    char detail[192];
    std::snprintf(
      detail, sizeof(detail),
      "四周余量 %.2fm 不足 %.2fm，暂停搜索旋转",
      clearance, p_.search_clearance);
    set_state(FollowState::Blocked, detail);
    return;
  }

  // 累计有效旋转时长（只在这里推进）
  search_.accrue(now);
  double v = 0.0;
  double w = search_.rate(bearing_rate_, search_.dir_used());
  shaper_.slew(v, w, now);
  publish_velocity(v, w);

  const char * arrow = search_.dir_used() >= 0.0 ? "左" : "右";
  char detail[192];
  std::snprintf(
    detail, sizeof(detail), "目标丢失，向%s转找人（%.1f/%.0fs, w=%+.2f）",
    arrow, search_.elapsed(), p_.search_duration, w);
  set_state(FollowState::SearchingPerson, detail);
}

}  // namespace cerberus_follow_cpp