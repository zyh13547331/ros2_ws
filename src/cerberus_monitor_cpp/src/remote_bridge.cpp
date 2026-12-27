#include "cerberus_monitor_cpp/remote_bridge.hpp"

#include <filesystem>
#include <fstream>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>

#include <tf2/exceptions.h>
#include <tf2/time.h>

#include "cerberus_monitor_cpp/sysinfo.hpp"

namespace cerberus_monitor_cpp {

namespace {

// 命令优先级：数字越小越优先。
// 急停/解除急停 0；人工接管 1；任务与导航 2；查询与配置 3。
const std::unordered_map<std::string, int> kPriority = {
  {"safety.estop", 0}, {"safety.clear_estop", 0}, {"safety.clear_fault", 0},
  {"teleop.enable", 1}, {"teleop.disable", 1}, {"teleop.cmd", 1},
  {"nav.goto_indoor", 2}, {"nav.goto_poi", 2}, {"nav.waypoints", 2}, {"nav.goto_outdoor", 2},
  {"nav.cancel", 2}, {"follow.start", 2}, {"follow.stop", 2},
  {"mode.set", 2}, {"task.pause", 2}, {"task.resume", 2}, {"task.cancel", 2},
  {"mode.get", 3}, {"task.status", 3}, {"telemetry.get", 3}, {"config.set", 3},
  {"localization.relocalize", 2},
  {"media.start", 3}, {"media.stop", 3}, {"media.snapshot", 3},
  {"voice.say", 3},
};

// 急停锁存期间仍放行（否则没法解除急停）
const std::set<std::string> kEstopAllowed = {
  "safety.estop", "safety.clear_estop", "safety.clear_fault",
  "mode.get", "task.status", "telemetry.get",
  "media.start", "media.stop", "media.snapshot", "voice.say",
};

// 人工接管期间放行：接管时最需要用嘴喊话（"请让一让"）
const std::set<std::string> kTeleopAllowed = {
  "teleop.cmd", "teleop.disable", "voice.say",
};

constexpr int kManualOverrideMinPriority = 2;
const std::set<std::string> kValidModes = {
  "idle", "follow", "waypoint", "estop", "teleop"};

double now_sec()
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

double wall_sec()
{
  using namespace std::chrono;
  return duration<double>(system_clock::now().time_since_epoch()).count();
}

// yaw -> 四元数 (z, w)。差速车只看 yaw，roll/pitch 忽略。
std::pair<double, double> quat_from_yaw(double yaw)
{
  return {std::sin(yaw * 0.5), std::cos(yaw * 0.5)};
}

double clampd(double v, double lo, double hi)
{
  return v < lo ? lo : (v > hi ? hi : v);
}

double as_float(const json & j, double def)
{
  if (j.is_number()) {
    return j.get<double>();
  }
  if (j.is_string()) {
    try {
      return std::stod(j.get<std::string>());
    } catch (const std::exception &) {
      return def;
    }
  }
  return def;
}

int as_int(const json & j, int def)
{
  if (j.is_number_integer()) {
    return j.get<int>();
  }
  if (j.is_number()) {
    return static_cast<int>(j.get<double>());
  }
  if (j.is_string()) {
    try {
      return std::stoi(j.get<std::string>());
    } catch (const std::exception &) {
      return def;
    }
  }
  return def;
}

// 诊断值是字符串，转换失败（含固件侧报的 'None'）一律给 null
json num_or_null(const std::string & s, bool as_int_type)
{
  if (s.empty() || s == "None") {
    return nullptr;
  }
  try {
    if (as_int_type) {
      return std::stoi(s);
    }
    return std::stod(s);
  } catch (const std::exception &) {
    return nullptr;
  }
}

}  // namespace

// ============================================================================
// 构造 / 析构
// ============================================================================

RemoteBridge::RemoteBridge()
: rclcpp::Node("remote_bridge")
{
  init_state();
  init_params();
  init_mqtt();
  init_ros();
  init_timers();
  register_handlers();

  RCLCPP_INFO(
    get_logger(), "remote_bridge started (C++): cmd=%s ack=%s event=%s",
    topic_command_.c_str(), topic_ack_.c_str(), topic_event_.c_str());
  publish_telemetry();
}

RemoteBridge::~RemoteBridge()
{
  // 先停 MQTT 网络线程，再析构 ROS 实体，避免回调访问已销毁的 publisher
  if (mqtt_) {
    mqtt_->stop();
  }
}

void RemoteBridge::init_state()
{
  scan_window_ = wall_sec();
  unsigned long long t = 0, i = 0;
  if (read_cpu_times(t, i)) {
    cpu_prev_total_ = t;
    cpu_prev_idle_ = i;
    have_cpu_prev_ = true;
  }
}

// ============================================================================
// 参数
// ============================================================================

void RemoteBridge::init_params()
{
  declare_parameter("broker_host", "100.103.205.8");
  declare_parameter("broker_port", 1883);
  declare_parameter("keepalive", 60);
  declare_parameter("qos", 1);
  declare_parameter("username", "");
  declare_parameter("password", "");
  declare_parameter("mqtt_tls", false);
  declare_parameter("mqtt_ca_certs", "");
  declare_parameter("mqtt_tls_insecure", false);
  declare_parameter("device_id", "cerberus_01");
  declare_parameter("mqtt_client_id", "");
  declare_parameter("mqtt_topic_prefix", "cerberus");
  declare_parameter("command_topic", "");

  declare_parameter("mode_service", "/cerberus/mode/set_mode");
  declare_parameter("get_mode_service", "/cerberus/mode/get_mode");
  declare_parameter("mode_state_topic", "/cerberus/mode/state");
  declare_parameter("cancel_topic", "/cerberus/nav/cancel");
  declare_parameter("estop_service", "/chassis/estop");
  declare_parameter("clear_fault_service", "/chassis/clear_fault");
  declare_parameter("navigate_to_pose_action", "/navigate_to_pose");
  declare_parameter("follow_waypoints_action", "/follow_waypoints");
  declare_parameter("initial_pose_topic", "/initialpose");
  declare_parameter("teleop_topic", "cmd_vel");
  declare_parameter("diagnostics_topic", "/diagnostics");
  declare_parameter("odom_topic", "odom");
  declare_parameter("scan_topic", "/scan");
  // 发导航目标点时推断朝向用（调用方没给 yaw 时）。
  // 与 Nav2 的 global_frame / robot_base_frame 保持一致。
  declare_parameter("map_frame", "map");
  declare_parameter("base_frame", "base_footprint");
  declare_parameter("voice_text_topic", "/cerberus/voice/text");
  declare_parameter("voice_intent_topic", "/cerberus/voice/intent");
  declare_parameter("voice_status_topic", "/cerberus/voice/status");
  declare_parameter("voice_level_topic", "/cerberus/voice/level");
  declare_parameter("voice_reply_topic", "/cerberus/voice/reply");
  declare_parameter("voice_say_topic", "/cerberus/voice/say");

  declare_parameter("indoor_mode", "waypoint");
  declare_parameter("outdoor_mode", "waypoint");
  declare_parameter("outdoor_enabled", false);
  declare_parameter("teleop_max_v", 0.30);
  declare_parameter("teleop_max_w", 0.80);
  declare_parameter("teleop_mode", "");
  declare_parameter("teleop_timeout", 0.5);
  declare_parameter("ack_teleop_cmd", false);
  declare_parameter("dispatch_rate", 50.0);
  declare_parameter("telemetry_interval", 2.0);
  declare_parameter("dedup_size", 200);
  declare_parameter("queue_size", 100);

  device_id_ = get_parameter("device_id").as_string();
  std::string prefix = get_parameter("mqtt_topic_prefix").as_string();
  if (prefix.empty()) {
    prefix = "cerberus";
  }

  topic_command_ = get_parameter("command_topic").as_string();
  if (topic_command_.empty()) {
    topic_command_ = prefix + "/" + device_id_ + "/command";
  }
  topic_ack_ = prefix + "/" + device_id_ + "/ack";
  topic_event_ = prefix + "/" + device_id_ + "/event";
  topic_telemetry_ = prefix + "/" + device_id_ + "/telemetry";

  topic_mode_state_ = get_parameter("mode_state_topic").as_string();
  topic_cancel_ = get_parameter("cancel_topic").as_string();
  topic_diagnostics_ = get_parameter("diagnostics_topic").as_string();
  topic_odom_ = get_parameter("odom_topic").as_string();
  topic_scan_ = get_parameter("scan_topic").as_string();
  topic_teleop_ = get_parameter("teleop_topic").as_string();
  topic_initial_pose_ = get_parameter("initial_pose_topic").as_string();
  map_frame_ = get_parameter("map_frame").as_string();
  base_frame_ = get_parameter("base_frame").as_string();
  topic_voice_text_ = get_parameter("voice_text_topic").as_string();
  topic_voice_intent_ = get_parameter("voice_intent_topic").as_string();
  topic_voice_status_ = get_parameter("voice_status_topic").as_string();
  topic_voice_level_ = get_parameter("voice_level_topic").as_string();
  topic_voice_reply_ = get_parameter("voice_reply_topic").as_string();
  topic_voice_say_ = get_parameter("voice_say_topic").as_string();

  teleop_max_v_cfg_ = std::abs(get_parameter("teleop_max_v").as_double());
  teleop_max_w_cfg_ = std::abs(get_parameter("teleop_max_w").as_double());
  teleop_max_v_ = teleop_max_v_cfg_;
  teleop_max_w_ = teleop_max_w_cfg_;
  teleop_timeout_ = std::max(0.1, get_parameter("teleop_timeout").as_double());
  teleop_mode_ = get_parameter("teleop_mode").as_string();
  indoor_mode_ = get_parameter("indoor_mode").as_string();
  outdoor_mode_ = get_parameter("outdoor_mode").as_string();
  outdoor_enabled_ = get_parameter("outdoor_enabled").as_bool();
  ack_teleop_cmd_ = get_parameter("ack_teleop_cmd").as_bool();
  telemetry_interval_ = get_parameter("telemetry_interval").as_double();
  dedup_size_ = static_cast<size_t>(
    std::max<int64_t>(10, get_parameter("dedup_size").as_int()));
  queue_size_ = static_cast<size_t>(
    std::max<int64_t>(10, get_parameter("queue_size").as_int()));
}

// ============================================================================
// MQTT
// ============================================================================

void RemoteBridge::init_mqtt()
{
  // client_id 必须与 monitor_node 不同，否则同 broker 上会互相踢下线
  std::string base_id = get_parameter("mqtt_client_id").as_string();
  if (base_id.empty()) {
    base_id = device_id_;
  }
  std::string client_id = base_id;
  if (client_id.size() < 7 ||
    client_id.compare(client_id.size() - 7, 7, "-bridge") != 0)
  {
    client_id += "-bridge";
  }

  MqttClient::Options opts;
  opts.host = get_parameter("broker_host").as_string();
  opts.port = static_cast<int>(get_parameter("broker_port").as_int());
  opts.client_id = client_id;
  opts.keepalive = static_cast<int>(get_parameter("keepalive").as_int());
  opts.qos = static_cast<int>(get_parameter("qos").as_int());
  opts.username = get_parameter("username").as_string();
  opts.password = get_parameter("password").as_string();
  opts.tls = get_parameter("mqtt_tls").as_bool();
  opts.ca_certs = get_parameter("mqtt_ca_certs").as_string();
  opts.tls_insecure = get_parameter("mqtt_tls_insecure").as_bool();

  mqtt_ = std::make_unique<MqttClient>(opts);
  mqtt_->subscribe(topic_command_, [this](const std::string & payload) {
      on_mqtt_message(payload);
    });
  mqtt_->connect();

  RCLCPP_INFO(get_logger(), "remote_bridge MQTT client_id=%s", client_id.c_str());
}

// ============================================================================
// ROS 实体
// ============================================================================

void RemoteBridge::init_ros()
{
  mode_client_ = create_client<cerberus_msgs::srv::SetMode>(
    get_parameter("mode_service").as_string());
  get_mode_client_ = create_client<std_srvs::srv::Trigger>(
    get_parameter("get_mode_service").as_string());
  estop_client_ = create_client<std_srvs::srv::SetBool>(
    get_parameter("estop_service").as_string());
  clear_fault_client_ = create_client<std_srvs::srv::Trigger>(
    get_parameter("clear_fault_service").as_string());

  nav_client_ = rclcpp_action::create_client<NavigateToPose>(
    this, get_parameter("navigate_to_pose_action").as_string());
  wps_client_ = rclcpp_action::create_client<FollowWaypoints>(
    this, get_parameter("follow_waypoints_action").as_string());

  // TF：只为「发目标点时推断车头朝向」。
  // 独立 Buffer + Listener，不与 nav2 共享，避免相互影响。
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(
    *tf_buffer_, this, false);

  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(topic_teleop_, 10);
  initial_pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    topic_initial_pose_, 10);

  sub_mode_state_ = create_subscription<std_msgs::msg::String>(
    topic_mode_state_, 10,
    [this](std_msgs::msg::String::ConstSharedPtr m) {on_mode_state(m);});
  // 本地命令入口：语音节点把 nav.goto_poi 等命令以与 MQTT 相同的 envelope
  // 发到这个话题，无需让语音节点自己连 broker。
  sub_local_cmd_ = create_subscription<std_msgs::msg::String>(
    declare_parameter<std::string>("local_cmd_topic", "/cerberus/local_command"), 10,
    [this](std_msgs::msg::String::ConstSharedPtr m) {on_local_command(m);});
  sub_cancel_ = create_subscription<std_msgs::msg::String>(
    topic_cancel_, 10,
    [this](std_msgs::msg::String::ConstSharedPtr m) {on_nav_cancel(m);});
  sub_diag_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    topic_diagnostics_, 10,
    [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m) {
      on_diagnostics(m);
    });

  if (!topic_voice_text_.empty()) {
    sub_voice_text_ = create_subscription<std_msgs::msg::String>(
      topic_voice_text_, 10,
      [this](std_msgs::msg::String::ConstSharedPtr m) {on_voice_text(m);});
  }
  if (!topic_voice_intent_.empty()) {
    sub_voice_intent_ = create_subscription<std_msgs::msg::String>(
      topic_voice_intent_, 10,
      [this](std_msgs::msg::String::ConstSharedPtr m) {on_voice_intent(m);});
  }
  if (!topic_voice_status_.empty()) {
    sub_voice_status_ = create_subscription<std_msgs::msg::String>(
      topic_voice_status_, 10,
      [this](std_msgs::msg::String::ConstSharedPtr m) {on_voice_status(m);});
  }
  if (!topic_voice_level_.empty()) {
    sub_voice_level_ = create_subscription<std_msgs::msg::String>(
      topic_voice_level_, 10,
      [this](std_msgs::msg::String::ConstSharedPtr m) {on_voice_level(m);});
  }
  if (!topic_voice_reply_.empty()) {
    sub_voice_reply_ = create_subscription<std_msgs::msg::String>(
      topic_voice_reply_, 10,
      [this](std_msgs::msg::String::ConstSharedPtr m) {on_voice_reply(m);});
  }
  if (!topic_voice_say_.empty()) {
    voice_say_pub_ = create_publisher<std_msgs::msg::String>(topic_voice_say_, 10);
  }

  // 动作回执（只加不改）：ack()/event() 除了发 MQTT，再同步一份到 ROS 话题，
  // 让 cloud_gateway 这类本地节点也能知道"动作有没有被接受 / 导航到没到"。
  // MQTT 仍是原通道，既有订阅者不受影响。
  feedback_pub_ = create_publisher<std_msgs::msg::String>(
    "/cerberus/remote/feedback", 10);

  sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
    topic_odom_, 10,
    [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odom(m);});

  // 雷达驱动是 BEST_EFFORT，订阅端不匹配就一帧收不到
  auto scan_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
  sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
    topic_scan_, scan_qos,
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {on_scan(m);});
}

void RemoteBridge::init_timers()
{
  const double dispatch_rate = std::max(
    1.0, get_parameter("dispatch_rate").as_double());
  timer_drain_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / dispatch_rate),
    [this]() {drain_queue();});
  timer_teleop_ = create_wall_timer(
    std::chrono::milliseconds(100), [this]() {teleop_watchdog();});
  if (telemetry_interval_ > 0.0) {
    timer_telemetry_ = create_wall_timer(
      std::chrono::duration<double>(telemetry_interval_),
      [this]() {publish_telemetry();});
  }
}

// ============================================================================
// 下行入口（MQTT 网络线程！不能碰 ROS future）
// ============================================================================

void RemoteBridge::on_local_command(const std_msgs::msg::String::ConstSharedPtr msg)
{
  if (!msg || msg->data.empty()) {
    return;
  }
  // 与 MQTT 完全同一条路径：解析、幂等去重、优先级仲裁、ACK 全部复用。
  on_mqtt_message(msg->data);
}

void RemoteBridge::on_mqtt_message(const std::string & payload)
{
  json cmd;
  try {
    cmd = json::parse(payload);
  } catch (const std::exception &) {
    ack("", false, "BAD_ENVELOPE", "payload 不是 JSON 对象");
    return;
  }
  if (!cmd.is_object()) {
    ack("", false, "BAD_ENVELOPE", "payload 不是 JSON 对象");
    return;
  }

  std::string msg_id = cmd.value("msg_id", std::string{});
  if (msg_id.empty()) {
    // 缺省时本地生成幂等键，保证后续 ack 能关联上
    static std::mt19937_64 rng{std::random_device{}()};
    char buf[32];
    std::snprintf(buf, sizeof(buf), "local-%012llx",
      static_cast<unsigned long long>(rng()) & 0xFFFFFFFFFFFFULL);
    msg_id = buf;
    cmd["msg_id"] = msg_id;
  }

  bool busy = false;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    for (const auto & kv : seen_) {
      if (kv.first == msg_id) {
        RCLCPP_DEBUG(get_logger(), "重复命令 %s，已忽略", msg_id.c_str());
        return;
      }
    }
    remember(msg_id);
    if (queue_.size() >= queue_size_) {
      // 【P3】ack 走 I/O（MQTT 发布），不能在持 queue_mutex_ 时调用
      busy = true;
    } else {
      queue_.push_back(std::move(cmd));
    }
  }
  if (busy) {
    ack(msg_id, false, "BUSY", "命令队列已满，请稍后重试");
    return;
  }
}

void RemoteBridge::remember(const std::string & msg_id)
{
  seen_.emplace_back(msg_id, now_sec());
  while (seen_.size() > dedup_size_) {
    seen_.pop_front();
  }
}

// ============================================================================
// 消费队列（ROS 线程）
// ============================================================================

void RemoteBridge::drain_queue()
{
  // 每次最多处理 8 条，避免一条慢命令把定时器拖住
  for (int i = 0; i < 8; ++i) {
    json cmd;
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (queue_.empty()) {
        return;
      }
      cmd = std::move(queue_.front());
      queue_.pop_front();
    }
    try {
      dispatch(cmd);
    } catch (const std::exception & exc) {
      // 业务代码出错不能拖垮节点
      RCLCPP_ERROR(get_logger(), "处理命令失败：%s", exc.what());
      ack(cmd.value("msg_id", std::string{}), false, "INTERNAL",
        std::string("内部错误：") + exc.what());
    }
  }
}

void RemoteBridge::dispatch(const json & cmd)
{
  const std::string ctype = cmd.value("command_type", std::string{});
  const std::string msg_id = cmd.value("msg_id", std::string{});
  const std::string task_id = cmd.value("task_id", std::string{});

  if (ctype.empty()) {
    ack(msg_id, false, "BAD_ENVELOPE", "缺少 command_type");
    return;
  }
  if (expired(cmd)) {
    ack(msg_id, false, "EXPIRED", "命令已超过 ttl_ms");
    return;
  }

  int priority = 2;
  {
    auto it = kPriority.find(ctype);
    if (it != kPriority.end()) {
      priority = it->second;
    }
  }
  // 【SV-1】仲裁优先级只能由本节点 kPriority 表决定，忽略外部报文里的
  // priority 字段（否则任意调用者发 priority:0 即可绕过人工接管拦截）。
  // 若 payload/命令本体携带 priority，仅记录告警，不采用。
  if (cmd.contains("priority") && cmd["priority"].is_number() &&
    as_int(cmd["priority"], priority) != priority)
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "忽略外部 priority 字段（command_type=%s）；仲裁优先级只取自内置表",
      ctype.c_str());
  }

  if ((estop_ || hardware_estop_) && kEstopAllowed.count(ctype) == 0) {
    ack(msg_id, false, "ESTOP_LATCHED", "急停已锁存，先发 safety.clear_estop");
    return;
  }
  if (teleop_ && priority >= kManualOverrideMinPriority &&
    kTeleopAllowed.count(ctype) == 0)
  {
    ack(msg_id, false, "MANUAL_OVERRIDE", "人工接管中，先发 teleop.disable");
    return;
  }

  auto it = handlers_.find(ctype);
  if (it == handlers_.end()) {
    ack(msg_id, false, "UNKNOWN_COMMAND", "不支持的命令 " + ctype);
    return;
  }

  json payload = cmd.contains("payload") ? cmd["payload"] : json::object();
  if (payload.is_string()) {
    try {
      payload = json::parse(payload.get<std::string>());
    } catch (const std::exception &) {
      payload = json::object();
    }
  }
  if (!payload.is_object()) {
    payload = json::object();
  }
  it->second(cmd, payload, msg_id, task_id);
}

bool RemoteBridge::expired(const json & cmd)
{
  // 放宽到 max(ttl, 2s)：车端与云端时钟不一定同步，严格按 ttl 会把
  // "时钟差 1s" 误判成过期。宁可多执行一条旧命令，也不能让整条链路失效。
  if (!cmd.contains("ts") || !cmd.contains("ttl_ms")) {
    return false;
  }
  if (cmd["ts"].is_null() || cmd["ttl_ms"].is_null()) {
    return false;
  }
  const double ts = as_float(cmd["ts"], 0.0);
  const double ttl_ms = as_float(cmd["ttl_ms"], 0.0);
  const double age = wall_sec() - ts;
  const double limit = std::max(ttl_ms / 1000.0, 2.0);
  // 负 age（时钟快于云端）不当作过期
  return limit > 0.0 && age > limit;
}

// ============================================================================
// 工具
// ============================================================================

void RemoteBridge::ack(
  const std::string & msg_id, bool ok, const std::string & code,
  const std::string & message, const json & extra)
{
  json payload{
    {"device_id", device_id_},
    {"msg_id", msg_id},
    {"ok", ok},
    {"code", code},
    {"message", message},
    {"ts", wall_sec()},
  };
  if (extra.is_object()) {
    for (auto it = extra.begin(); it != extra.end(); ++it) {
      payload[it.key()] = it.value();
    }
  }
  mqtt_->publish(topic_ack_, payload.dump());
  if (feedback_pub_) {
    json fb = payload;
    fb["type"] = "ack";
    std_msgs::msg::String m;
    m.data = fb.dump();
    feedback_pub_->publish(m);
  }
}

void RemoteBridge::event(
  const std::string & kind, const std::string & message, const json & fields)
{
  json payload{
    {"device_id", device_id_},
    {"ts", wall_sec()},
    {"kind", kind},
    {"message", message},
  };
  if (fields.is_object()) {
    for (auto it = fields.begin(); it != fields.end(); ++it) {
      payload[it.key()] = it.value();
    }
  }
  mqtt_->publish(topic_event_, payload.dump());
  if (feedback_pub_) {
    json fb = payload;
    fb["type"] = "event";
    std_msgs::msg::String m;
    m.data = fb.dump();
    feedback_pub_->publish(m);
  }
  RCLCPP_INFO(get_logger(), "event %s: %s", kind.c_str(), message.c_str());
}

json RemoteBridge::get_field(
  const json & payload, const json & cmd, const std::string & key,
  const json & def)
{
  // 先查 payload，再查顶层（兼容老格式：参数平铺在命令里）
  if (payload.is_object() && payload.contains(key)) {
    return payload[key];
  }
  if (cmd.is_object() && cmd.contains(key)) {
    return cmd[key];
  }
  return def;
}

double RemoteBridge::get_double(
  const json & payload, const json & cmd, const std::string & key, double def)
{
  return as_float(get_field(payload, cmd, key), def);
}

int RemoteBridge::get_int(
  const json & payload, const json & cmd, const std::string & key, int def)
{
  return as_int(get_field(payload, cmd, key), def);
}

std::string RemoteBridge::get_str(
  const json & payload, const json & cmd, const std::string & key,
  const std::string & def)
{
  json v = get_field(payload, cmd, key);
  return v.is_string() ? v.get<std::string>() : def;
}



namespace {
std::string goal_status_name(rclcpp_action::ResultCode code)
{
  using RC = rclcpp_action::ResultCode;
  switch (code) {
    case RC::SUCCEEDED: return "SUCCEEDED";
    case RC::CANCELED:  return "CANCELED";
    case RC::ABORTED:   return "ABORTED";
    default:            return "UNKNOWN";
  }
}
}  // namespace

// ============================================================================
// 处理器注册表
// ============================================================================

void RemoteBridge::register_handlers()
{
  handlers_ = {
    {"mode.set", [this](auto & a, auto & b, auto & c, auto & d) {cmd_mode_set(a, b, c, d);}},
    {"mode.get", [this](auto & a, auto & b, auto & c, auto & d) {cmd_mode_get(a, b, c, d);}},
    {"follow.start", [this](auto & a, auto & b, auto & c, auto & d) {cmd_follow_start(a, b, c, d);}},
    {"follow.stop", [this](auto & a, auto & b, auto & c, auto & d) {cmd_follow_stop(a, b, c, d);}},
    {"nav.goto_indoor", [this](auto & a, auto & b, auto & c, auto & d) {cmd_nav_goto_indoor(a, b, c, d);}},
    {"nav.goto_poi", [this](auto & a, auto & b, auto & c, auto & d) {cmd_nav_goto_poi(a, b, c, d);}},
    {"nav.waypoints", [this](auto & a, auto & b, auto & c, auto & d) {cmd_nav_waypoints(a, b, c, d);}},
    {"nav.goto_outdoor", [this](auto & a, auto & b, auto & c, auto & d) {cmd_nav_goto_outdoor(a, b, c, d);}},
    {"nav.cancel", [this](auto & a, auto & b, auto & c, auto & d) {cmd_nav_cancel(a, b, c, d);}},
    {"task.cancel", [this](auto & a, auto & b, auto & c, auto & d) {cmd_task_cancel(a, b, c, d);}},
    {"task.pause", [this](auto & a, auto & b, auto & c, auto & d) {cmd_task_pause(a, b, c, d);}},
    {"task.resume", [this](auto & a, auto & b, auto & c, auto & d) {cmd_task_resume(a, b, c, d);}},
    {"task.status", [this](auto & a, auto & b, auto & c, auto & d) {cmd_task_status(a, b, c, d);}},
    {"telemetry.get", [this](auto & a, auto & b, auto & c, auto & d) {cmd_telemetry_get(a, b, c, d);}},
    {"teleop.enable", [this](auto & a, auto & b, auto & c, auto & d) {cmd_teleop_enable(a, b, c, d);}},
    {"teleop.cmd", [this](auto & a, auto & b, auto & c, auto & d) {cmd_teleop_cmd(a, b, c, d);}},
    {"teleop.disable", [this](auto & a, auto & b, auto & c, auto & d) {cmd_teleop_disable(a, b, c, d);}},
    {"safety.estop", [this](auto & a, auto & b, auto & c, auto & d) {cmd_safety_estop(a, b, c, d);}},
    {"safety.clear_estop", [this](auto & a, auto & b, auto & c, auto & d) {cmd_safety_clear_estop(a, b, c, d);}},
    {"safety.clear_fault", [this](auto & a, auto & b, auto & c, auto & d) {cmd_safety_clear_fault(a, b, c, d);}},
    {"media.start", [this](auto & a, auto & b, auto & c, auto & d) {cmd_media_start(a, b, c, d);}},
    {"media.stop", [this](auto & a, auto & b, auto & c, auto & d) {cmd_media_stop(a, b, c, d);}},
    {"media.snapshot", [this](auto & a, auto & b, auto & c, auto & d) {cmd_media_snapshot(a, b, c, d);}},
    {"config.set", [this](auto & a, auto & b, auto & c, auto & d) {cmd_config_set(a, b, c, d);}},
    {"localization.relocalize", [this](auto & a, auto & b, auto & c, auto & d) {cmd_localization_relocalize(a, b, c, d);}},
    {"voice.say", [this](auto & a, auto & b, auto & c, auto & d) {cmd_voice_say(a, b, c, d);}},
  };
}

// ============================================================================
// 模式 / 任务
// ============================================================================

void RemoteBridge::cmd_mode_set(
  const json & cmd, const json & payload, const std::string & msg_id,
  const std::string & task_id)
{
  std::string mode = get_str(payload, cmd, "mode", "");
  std::transform(mode.begin(), mode.end(), mode.begin(),
    [](unsigned char c) {return std::tolower(c);});
  if (kValidModes.count(mode) == 0) {
    ack(msg_id, false, "BAD_ARGUMENT",
      "未知模式 '" + mode + "'，可选 idle / follow / waypoint / estop / teleop");
    return;
  }
  if (!activate_mode(mode)) {
    ack(msg_id, false, "NOT_READY", "mode_manager 未运行（use_task=false？）",
      {{"task_id", task_id}});
    return;
  }
  // 用户显式选任务 -> 更新基准模式。estop 是叠加态，不能作为"解除后回到的任务"
  if (mode != "estop") {
    base_mode_ = mode;
    base_mode_user_set_ = true;
  }
  ack(msg_id, true, "ACCEPTED", "已请求切到 " + mode, {{"task_id", task_id}});
}

void RemoteBridge::cmd_mode_get(
  const json & /*cmd*/, const json & /*payload*/, const std::string & msg_id,
  const std::string & task_id)
{
  if (!get_mode_client_->service_is_ready()) {
    ack(msg_id, false, "NOT_READY", "mode_manager 未运行（use_task=false？）",
      {{"mode", mode_}, {"task_id", task_id}});
    return;
  }
  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  get_mode_client_->async_send_request(req,
    [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture fut) {
      try {
        auto resp = fut.get();
        event("mode_state", resp->message, {{"success", resp->success}});
      } catch (const std::exception & exc) {
        event("mode_get_error", exc.what());
      }
    });
  ack(msg_id, true, "ACCEPTED", "已查询当前模式",
    {{"mode", mode_}, {"task_id", task_id}});
}

void RemoteBridge::cmd_follow_start(
  const json & cmd, const json & payload, const std::string & msg_id,
  const std::string & task_id)
{
  std::string note;
  std::string target_class = get_str(payload, cmd, "target_class", "");
  if (!target_class.empty()) {
    note = "；target_class=" + target_class + " 需在 mode_manager 配 classes_follow";
  }
  if (!activate_mode("follow")) {
    ack(msg_id, false, "NOT_READY", "mode_manager 未运行，无法切到跟随模式",
      {{"task_id", task_id}});
    return;
  }
  base_mode_ = "follow";
  base_mode_user_set_ = true;
  ack(msg_id, true, "ACCEPTED", "已切到跟随模式" + note, {{"task_id", task_id}});
}

void RemoteBridge::cmd_follow_stop(
  const json & /*cmd*/, const json & /*payload*/, const std::string & msg_id,
  const std::string & task_id)
{
  // 显式停跟随 = 用户要回空闲，基准模式同步改成 idle
  base_mode_ = "idle";
  activate_mode("idle");
  ack(msg_id, true, "ACCEPTED", "已退出跟随", {{"task_id", task_id}});
}

// ============================================================================
// 导航
// ============================================================================

void RemoteBridge::cmd_nav_goto_indoor(
  const json & cmd, const json & payload, const std::string & msg_id,
  const std::string & task_id)
{
  json jx = get_field(payload, cmd, "x");
  json jy = get_field(payload, cmd, "y");
  if (!jx.is_number() || !jy.is_number()) {
    ack(msg_id, false, "BAD_ARGUMENT", "缺少数值型 x/y");
    return;
  }
  const double x = jx.get<double>();
  const double y = jy.get<double>();

  // 把收到的原始报文打出来（DEBUG 级，排查时开 --log-level debug）。
  // 用于确认「网页到底有没有带 yaw_deg」——这是判断绕圈原因的第一手证据。
  RCLCPP_DEBUG(
    get_logger(), "收到 goto_indoor 原始 payload: %s", payload.dump().c_str());

  // 朝向三种来源，优先级从高到低：
  //   1) 显式 yaw（弧度）      2) 显式 yaw_deg（度）
  //   3) 都没给 -> 用「车当前位置指向目标点」的方位角
  //
  // 第 3 条是本函数最容易踩的坑：面板的朝向输入框默认值是 0，
  // 于是每次点地图都等于「到点后必须让车头正对 map +X」。
  // 而本车 min_vel_x=0.0（不能倒车），当目标朝向与实际接近方向
  // 相差较大时，车只能往前走弧线绕过去再绕回来对准 ——
  // 现象就是「从边上绕过去再绕回来，到点上再转」。
  // 改用行进方向当朝向，车直着走到点上，末端不需要转身。
  //
  // 注意：显式给 0 仍然算「显式」（例如语音/云端明确要求朝东），
  // 只有【两个字段都不存在】时才自动推断。
  json jyaw = get_field(payload, cmd, "yaw");
  json jyaw_deg = get_field(payload, cmd, "yaw_deg");
  double yaw = 0.0;
  const bool yaw_given = !jyaw.is_null() || !jyaw_deg.is_null();
  if (!jyaw.is_null()) {
    yaw = as_float(jyaw, 0.0);
  } else if (!jyaw_deg.is_null()) {
    yaw = as_float(jyaw_deg, 0.0) * M_PI / 180.0;
  } else {
    const auto heading = heading_to_goal(x, y);
    if (heading) {
      yaw = *heading;
    } else {
      // 查不到位姿就退回 0，并明确告知 —— 静默用 0 会让用户以后
      // 再遇到同样的绕圈现象却找不到原因。
      RCLCPP_WARN(
        get_logger(),
        "未指定朝向且查不到 %s->%s 的 TF，目标朝向退回 0°",
        map_frame_.c_str(), base_frame_.c_str());
    }
  }
  const std::string frame_id = get_str(payload, cmd, "frame_id", "map");

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = frame_id;
  pose.header.stamp = now();
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  auto q = quat_from_yaw(yaw);
  pose.pose.orientation.z = q.first;
  pose.pose.orientation.w = q.second;

  base_mode_ = indoor_mode_;
  activate_mode(indoor_mode_);

  char summary[160];
  std::snprintf(summary, sizeof(summary), "室内点 (%.2f, %.2f, yaw=%.1f°%s)",
    x, y, yaw * 180.0 / M_PI, yaw_given ? "" : " 行进方向");
  // 【2026-12-13】这一行必须有：排查「到点绕圈」时唯一能确认
  // 「网页到底发了什么朝向 / 车端推算出什么朝向」的观测点。
  // 之前 summary 只塞进事件、不打日志，导致无法判断修复是否生效。
  RCLCPP_INFO(
    get_logger(), "导航目标 %s（yaw 来源=%s）",
    summary, yaw_given ? "调用方显式指定" : "按行进方向推断");
  send_nav_goal(pose, msg_id, task_id, summary);
}

// 用「车当前位置 -> 目标点」的方位角作为目标朝向。
// 取不到 TF 返回 nullopt，由调用方决定退回什么值。
//
// 【绝不能带 timeout】本函数在 ROS 定时器回调（timer_drain_ 消费命令队列）
// 里执行。带 timeout 的 lookupTransform 内部走 Buffer::waitForTransform，
// 会建一次性 timer + 条件变量阻塞等待；而该 timer 只能由 executor 执行，
// executor 此刻正卡在本回调里 → 永不唤醒 → 整条链路死锁
// （与 costmap 点云打戳踩的是同一个坑）。
// 因此这里用 TimePointZero + 无 timeout 重载：有数据立刻返回，没有就抛异常，
// 绝不阻塞。
std::optional<double> RemoteBridge::heading_to_goal(double gx, double gy) const
{
  if (!tf_buffer_) {
    return std::nullopt;
  }
  geometry_msgs::msg::TransformStamped tf;
  try {
    tf = tf_buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
  } catch (const tf2::TransformException & e) {
    // 定位还没起来（SLAM 首帧前、AMCL 未收敛）时会走到这里，属正常情况。
    RCLCPP_DEBUG(
      get_logger(), "lookupTransform(%s->%s) 失败：%s",
      map_frame_.c_str(), base_frame_.c_str(), e.what());
    return std::nullopt;
  }
  const auto & t = tf.transform.translation;
  const double dx = gx - t.x;
  const double dy = gy - t.y;
  // 目标点离车太近时方位角没有意义（atan2 抖动），也不算可用的朝向。
  if (std::hypot(dx, dy) < 0.05) {
    return std::nullopt;
  }
  return std::atan2(dy, dx);
}

// 按「点位名」导航：先去 pois.json 查这张地图的点位表，再复用室内点逻辑。
// 找不到点位就明确回 BAD_ARGUMENT，不能静默什么都不做 —— 语音侧无法区分
// "没听到"和"点位不存在"，用户会觉得机器人没反应。
void RemoteBridge::cmd_nav_goto_poi(
  const json & cmd, const json & payload, const std::string & msg_id,
  const std::string & task_id)
{
  const std::string name = get_str(payload, cmd, "name", "");
  if (name.empty()) {
    ack(msg_id, false, "BAD_ARGUMENT", "缺少点位名 name");
    return;
  }
  // 点位文件与探针共用：~/ros2_ws/src/cerberus_mapping/maps/pois.json
  std::string maps_dir;
  {
    const char * home = std::getenv("HOME");
    maps_dir = std::string(home ? home : "/root") +
      "/ros2_ws/src/cerberus_mapping/maps";
  }
  std::string map_name = get_str(payload, cmd, "map", "");
  if (map_name.empty()) {
    // 缺省取最新那张图，与网页/探针 /map/meta 的 map_name 保持一致
    try {
      for (const auto & de : std::filesystem::directory_iterator(maps_dir)) {
        if (!de.is_regular_file()) {
          continue;
        }
        const std::string ext = de.path().extension().string();
        if (ext == ".yaml" || ext == ".pgm") {
          map_name = de.path().stem().string();
          break;
        }
      }
    } catch (const std::exception &) {
      // 目录不存在等，走下面的空名报错
    }
  }
  if (map_name.empty()) {
    ack(msg_id, false, "BAD_ARGUMENT", "没有可用地图");
    return;
  }

  // 这里刻意不做 JSON 解析复用（monitor 包不依赖探针包的 poi_store），
  // 直接读同一个文件、同一套字段，保持两边格式一致即可。
  json all;
  try {
    std::ifstream in(maps_dir + "/pois.json");
    if (in) {
      in >> all;
    }
  } catch (const std::exception & e) {
    ack(msg_id, false, "BAD_ARGUMENT", std::string("点位文件损坏：") + e.what());
    return;
  }
  if (!all.is_object() || !all.contains(map_name) || !all[map_name].is_array()) {
    ack(msg_id, false, "BAD_ARGUMENT",
      "地图 " + map_name + " 还没有点位，先在网页上添加");
    return;
  }

  const json & arr = all[map_name];
  json found = nullptr;
  for (const auto & p : arr) {
    if (!p.is_object() || !p.contains("name") || !p["name"].is_string()) {
      continue;
    }
    bool hit = (p["name"].get<std::string>() == name);
    if (!hit && p.contains("aliases") && p["aliases"].is_array()) {
      for (const auto & a : p["aliases"]) {
        if (a.is_string() && a.get<std::string>() == name) {
          hit = true;
          break;
        }
      }
    }
    if (hit) {
      found = p;
      break;
    }
  }
  if (found.is_null()) {
    ack(msg_id, false, "BAD_ARGUMENT", "找不到点位「" + name + "」");
    return;
  }
  if (!found.contains("x") || !found.contains("y")) {
    ack(msg_id, false, "BAD_ARGUMENT", "点位「" + name + "」缺少坐标");
    return;
  }

  RCLCPP_INFO(get_logger(), "点位导航：name=%s map=%s -> (%.2f, %.2f) yaw=%.1f",
    name.c_str(), map_name.c_str(), found["x"].get<double>(), found["y"].get<double>(),
    found.value("yaw_deg", 0.0));

  // 转交给室内点逻辑：把解析出的坐标塞进 payload 再走一遍
  json p2 = payload;
  p2["x"] = found["x"];
  p2["y"] = found["y"];
  p2["frame_id"] = "map";
  if (found.contains("yaw_deg")) {
    p2["yaw_deg"] = found["yaw_deg"];
  }
  cmd_nav_goto_indoor(cmd, p2, msg_id, task_id);
}

void RemoteBridge::cmd_nav_waypoints(
  const json & cmd, const json & payload, const std::string & msg_id,
  const std::string & task_id)
{
  json points = get_field(payload, cmd, "points");
  if (!points.is_array() || points.empty()) {
    ack(msg_id, false, "BAD_ARGUMENT", "points 必须是非空数组");
    return;
  }

  std::vector<geometry_msgs::msg::PoseStamped> poses;
  int index = 0;
  // 逐点朝向的推断基准：首点用「车当前位置」，其后各点用「上一个点」。
  // 这样巡航时每个航点的车头朝向都顺着行进方向，不会每到一点就原地转头。
  // 上一个点的坐标走完后更新，所以放在循环外。
  double prev_x = 0.0, prev_y = 0.0;
  bool have_prev = false;
  // 只有整个清单一个朝向都没写时，才去查车的位置（避免白查）
  if (tf_buffer_) {
    try {
      const auto tf = tf_buffer_->lookupTransform(
        map_frame_, base_frame_, tf2::TimePointZero);
      prev_x = tf.transform.translation.x;
      prev_y = tf.transform.translation.y;
      have_prev = true;
    } catch (const tf2::TransformException &) {
      // 拿不到车位置就退回原来的行为（首点朝向 0），不影响功能
    }
  }
  for (const auto & point : points) {
    if (!point.is_object()) {
      ack(msg_id, false, "BAD_ARGUMENT",
        "points[" + std::to_string(index) + "] 不是对象");
      return;
    }
    if (!point.contains("x") || !point.contains("y") ||
      !point["x"].is_number() || !point["y"].is_number())
    {
      ack(msg_id, false, "BAD_ARGUMENT",
        "points[" + std::to_string(index) + "] 缺少数值型 x/y");
      return;
    }
    const double px = point["x"].get<double>();
    const double py = point["y"].get<double>();
    double pyaw = 0.0;
    if (point.contains("yaw") && !point["yaw"].is_null()) {
      pyaw = as_float(point["yaw"], 0.0);
    } else if (point.contains("yaw_deg") && !point["yaw_deg"].is_null()) {
      pyaw = as_float(point["yaw_deg"], 0.0) * M_PI / 180.0;
    } else if (have_prev) {
      // 没写朝向 -> 顺着「上一个点（首点为车）-> 本点」的方向。
      // 与单点导航同理：朝向钉死成 0 会逼车绕大圈再转回来。
      const double dx = px - prev_x;
      const double dy = py - prev_y;
      if (std::hypot(dx, dy) >= 0.05) {
        pyaw = std::atan2(dy, dx);
      }
    }
    prev_x = px;
    prev_y = py;
    have_prev = true;
    geometry_msgs::msg::PoseStamped stamped;
    stamped.header.frame_id = point.value("frame_id", std::string{"map"});
    stamped.header.stamp = now();
    stamped.pose.position.x = px;
    stamped.pose.position.y = py;
    auto q = quat_from_yaw(pyaw);
    stamped.pose.orientation.z = q.first;
    stamped.pose.orientation.w = q.second;
    poses.push_back(stamped);
    ++index;
  }

  const int loops = std::max(0, get_int(payload, cmd, "loops", 0));

  std::string note;
  if (!get_field(payload, cmd, "pause_ms").is_null()) {
    note = "；pause_ms 由 Nav2 的 wait_at_waypoint 统一控制，逐点无效";
  }

  base_mode_ = indoor_mode_;
  activate_mode(indoor_mode_);

  char summary[160];
  std::snprintf(summary, sizeof(summary), "%zu 个航点%s",
    poses.size(), note.c_str());
  send_waypoints_goal(poses, loops, msg_id, task_id, summary);
}

void RemoteBridge::cmd_nav_goto_outdoor(
  const json & /*cmd*/, const json & /*payload*/, const std::string & msg_id,
  const std::string & task_id)
{
  // 诚实拒绝：工程里没有 GPS/RTK 融合与经纬度导航
  const std::string reason = outdoor_enabled_
    ? "室外点未实现：无 GPS/RTK 融合与经纬度导航，仅保留接口"
    : "室外点默认关闭（outdoor_enabled=false），且当前无 GPS/RTK 融合实现";
  ack(msg_id, false, "UNSUPPORTED", reason,
    {{"mode", outdoor_mode_}, {"task_id", task_id}});
}

void RemoteBridge::cmd_nav_cancel(
  const json & /*cmd*/, const json & /*payload*/, const std::string & msg_id,
  const std::string & task_id)
{
  const bool cancelled = cancel_active_goal();
  paused_ = false;
  base_mode_ = "idle";
  activate_mode("idle");
  ack(msg_id, true, "ACCEPTED",
    cancelled ? "已取消导航" : "当前没有活动导航", {{"task_id", task_id}});
}

void RemoteBridge::cmd_task_cancel(
  const json & /*cmd*/, const json & /*payload*/, const std::string & msg_id,
  const std::string & task_id)
{
  const bool cancelled = cancel_active_goal();
  paused_ = false;
  have_last_nav_ = false;
  have_last_wps_ = false;
  base_mode_ = "idle";
  activate_mode("idle");
  ack(msg_id, true, "ACCEPTED",
    std::string("任务已取消（活动目标：") + (cancelled ? "是" : "否") + "）",
    {{"task_id", task_id}});
}

void RemoteBridge::cmd_task_pause(
  const json & /*cmd*/, const json & /*payload*/, const std::string & msg_id,
  const std::string & task_id)
{
  if (!have_last_nav_ && !have_last_wps_) {
    ack(msg_id, false, "NO_TASK", "没有可暂停的任务");
    return;
  }
  const bool cancelled = cancel_active_goal();
  paused_ = true;
  activate_mode("idle");
  ack(msg_id, true, "ACCEPTED",
    cancelled ? "任务已暂停" : "任务已标记暂停", {{"task_id", task_id}});
}

void RemoteBridge::cmd_task_resume(
  const json & /*cmd*/, const json & /*payload*/, const std::string & msg_id,
  const std::string & task_id)
{
  if (!paused_ || (!have_last_nav_ && !have_last_wps_)) {
    ack(msg_id, false, "NO_TASK", "没有可恢复的任务");
    return;
  }
  paused_ = false;
  base_mode_ = indoor_mode_;
  activate_mode(indoor_mode_);
  // 注意：resume 是"重新下发上次目标"，不是从断点续跑；
  // Nav2 的 FollowWaypoints 没有断点续跑语义，只能整串重发
  if (have_last_nav_) {
    send_nav_goal(last_nav_pose_, msg_id, task_id, "恢复任务");
  } else {
    send_waypoints_goal(last_wps_poses_, last_wps_loops_, msg_id, task_id, "恢复任务");
  }
}

void RemoteBridge::cmd_task_status(
  const json & /*cmd*/, const json & /*payload*/, const std::string & msg_id,
  const std::string & task_id)
{
  json state{
    {"mode", mode_},
    {"estop", estop_},
    {"teleop", teleop_},
    {"paused", paused_},
    {"active_goal", active_kind_.empty() ? json(nullptr) : json(active_kind_)},
    {"mqtt_connected", mqtt_->is_connected()},
  };
  ack(msg_id, true, "OK", "当前状态", {{"state", state}, {"task_id", task_id}});
}

void RemoteBridge::cmd_telemetry_get(
  const json & /*cmd*/, const json & /*payload*/, const std::string & msg_id,
  const std::string & task_id)
{
  publish_telemetry();
  ack(msg_id, true, "OK", "遥测已发布到 telemetry 主题", {{"task_id", task_id}});
}

// ============================================================================
// 人工控制
// ============================================================================

void RemoteBridge::cmd_teleop_enable(
  const json & cmd, const json & payload, const std::string & msg_id,
  const std::string & task_id)
{
  teleop_ = true;
  teleop_last_ = now_sec();
  // 人工接管是"瞬时叠加"：不改 base_mode。松开后 _stop_teleop 会回到
  // 进入接管前的任务（base_mode），而不是写死 idle

  const double max_v = std::abs(
    get_double(payload, cmd, "max_v", teleop_max_v_));
  const double max_w = std::abs(
    get_double(payload, cmd, "max_w", teleop_max_w_));
  // 只允许收紧，不允许通过远程把上限放大到超过本节点配置
  teleop_max_v_ = std::min(max_v, teleop_max_v_cfg_);
  teleop_max_w_ = std::min(max_w, teleop_max_w_cfg_);

  json notes = json::array();
  if (!teleop_mode_.empty()) {
    if (activate_mode(teleop_mode_)) {
      notes.push_back("已请求模式 " + teleop_mode_);
    } else {
      notes.push_back("mode_manager 未运行，teleop_mode 未生效");
    }
  } else if (mode_manager_alive()) {
    // 仲裁器在 idle 时会 20Hz 输出 0，人工控制会被它盖掉
    notes.push_back(
      "注意：mode_manager 在线，需把它切到会转发 " + topic_teleop_ + " 的模式");
  }
  ack(msg_id, true, "ACCEPTED", "人工接管已开启",
      {{"notes", notes}, {"max_v", teleop_max_v_}, {"max_w", teleop_max_w_},
      {"task_id", task_id}});
  event("teleop_started", "人工接管开始",
    {{"max_v", teleop_max_v_}, {"max_w", teleop_max_w_}});
}

void RemoteBridge::cmd_teleop_cmd(
  const json & cmd, const json & payload, const std::string & msg_id,
  const std::string & /*task_id*/)
{
  if (!teleop_) {
    // 按住方向键时 cmd 是 10~20Hz。接管已失效（看门狗超时/手动 disable）后
    // 若每帧都回 ack，MQTT 流量直接翻倍，而调用方只需要知道一次。
    // 与 ack_teleop_cmd 的初衷一致：限到 1 秒一次。
    const double now = now_sec();
    if (now - need_enable_ack_at_ >= 1.0) {
      need_enable_ack_at_ = now;
      ack(msg_id, false, "NEED_ENABLE", "请先发送 teleop.enable");
    }
    return;
  }
  const double vx = clampd(get_double(payload, cmd, "vx", 0.0),
      -teleop_max_v_, teleop_max_v_);
  const double wz = clampd(get_double(payload, cmd, "wz", 0.0),
      -teleop_max_w_, teleop_max_w_);
  geometry_msgs::msg::Twist twist;
  twist.linear.x = vx;
  twist.angular.z = wz;
  cmd_pub_->publish(twist);
  teleop_last_ = now_sec();
  if (ack_teleop_cmd_) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "vx=%.2f wz=%.2f", vx, wz);
    ack(msg_id, true, "OK", buf);
  }
}

void RemoteBridge::cmd_teleop_disable(
  const json & /*cmd*/, const json & /*payload*/, const std::string & msg_id,
  const std::string & task_id)
{
  stop_teleop("收到 teleop.disable");
  ack(msg_id, true, "ACCEPTED", "人工接管已结束", {{"task_id", task_id}});
}

void RemoteBridge::stop_teleop(const std::string & reason)
{
  if (!teleop_) {
    return;
  }
  teleop_ = false;
  cmd_pub_->publish(geometry_msgs::msg::Twist());   // 立刻发一帧 0，不等看门狗
  activate_mode(base_mode_);
  event("teleop_stopped", reason);
}

void RemoteBridge::teleop_watchdog()
{
  // 人工控制断线兜底：4G 掉线时不能指望调用方再发一帧 0
  if (!teleop_) {
    return;
  }
  if (now_sec() - teleop_last_ > teleop_timeout_) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "%.1fs 未收到 teleop.cmd，自动停车",
      teleop_timeout_);
    stop_teleop(buf);
  }
}

// ============================================================================
// 安全
// ============================================================================

void RemoteBridge::cmd_safety_estop(
  const json & /*cmd*/, const json & /*payload*/, const std::string & msg_id,
  const std::string & task_id)
{
  // 先确认服务真的调得到，再改本地状态：否则底盘没收到急停，云端却以为
  // 已锁存，后续所有任务都会被 MANUAL/ESTOP 规则莫名其妙地拒掉
  if (!call_set_bool(estop_client_, true, "chassis/estop(true)")) {
    ack(msg_id, false, "NOT_READY", "chassis/estop 服务不可用，未下发急停");
    return;
  }
  estop_ = true;
  teleop_ = false;
  paused_ = false;
  cmd_pub_->publish(geometry_msgs::msg::Twist());
  cancel_active_goal();
  activate_mode("estop");
  ack(msg_id, true, "ACCEPTED", "急停已下发", {{"task_id", task_id}});
  event("estop", "远程急停", {{"task_id", task_id}});
}

void RemoteBridge::cmd_safety_clear_estop(
  const json & /*cmd*/, const json & /*payload*/, const std::string & msg_id,
  const std::string & task_id)
{
  if (!call_set_bool(estop_client_, false, "chassis/estop(false)")) {
    ack(msg_id, false, "NOT_READY", "chassis/estop 服务不可用，未解除急停");
    return;
  }
  estop_ = false;
  // 急停是叠加态，解除后回到急停前的任务模式，不要甩回空闲
  activate_mode(base_mode_);
  ack(msg_id, true, "ACCEPTED",
    "急停解除已下发（回到 " + base_mode_ + "）", {{"task_id", task_id}});
}

void RemoteBridge::cmd_safety_clear_fault(
  const json & /*cmd*/, const json & /*payload*/, const std::string & msg_id,
  const std::string & /*task_id*/)
{
  if (!call_trigger(clear_fault_client_, "chassis/clear_fault")) {
    ack(msg_id, false, "NOT_READY", "chassis/clear_fault 服务不可用");
    return;
  }
  ack(msg_id, true, "ACCEPTED", "清故障已下发");
}

// ============================================================================
// 视频（RTC，仅留接口）
// ============================================================================

void RemoteBridge::cmd_media_start(
  const json &, const json &, const std::string & msg_id, const std::string & task_id)
{
  ack(msg_id, false, "UNSUPPORTED",
    "视频走 WebRTC，信令与推流在媒体服务侧，本节点不承载视频通道",
    {{"task_id", task_id}});
}

void RemoteBridge::cmd_media_stop(
  const json &, const json &, const std::string & msg_id, const std::string & task_id)
{
  ack(msg_id, false, "UNSUPPORTED",
    "视频走 WebRTC，请向媒体服务发送停止指令", {{"task_id", task_id}});
}

void RemoteBridge::cmd_media_snapshot(
  const json &, const json &, const std::string & msg_id, const std::string & task_id)
{
  ack(msg_id, false, "UNSUPPORTED",
    "抓拍未实现；当前可从 /camera 图像话题本地取帧", {{"task_id", task_id}});
}

// ============================================================================
// 配置 / 定位
// ============================================================================

void RemoteBridge::cmd_config_set(
  const json & /*cmd*/, const json & payload, const std::string & msg_id,
  const std::string & task_id)
{
  // 只放开本节点自己的可热改参数。不代理 mode_manager / Nav2 的参数：
  // 它们大多在初始化时读进成员变量，改了不生效，远程改完反而误导操作员
  json applied = json::object();
  for (const char * key : {"teleop_max_v", "teleop_max_w"}) {
    if (!payload.contains(key)) {
      continue;
    }
    const bool is_v = std::string(key) == "teleop_max_v";
    // 【SV-2】远程只能收紧、不能放大：钳到硬配置上限（与 cmd_teleop_enable
    // 的 min(value, cfg) 口径一致）。
    const double raw = std::abs(as_float(payload[key], is_v ? teleop_max_v_ : teleop_max_w_));
    const double value = std::min(raw, is_v ? teleop_max_v_cfg_ : teleop_max_w_cfg_);
    if (value < raw) {
      RCLCPP_WARN(
        get_logger(),
        "config.set %s=%.3f 超过硬上限 %.3f，已钳制", key, raw,
        is_v ? teleop_max_v_cfg_ : teleop_max_w_cfg_);
    }
    if (is_v) {
      teleop_max_v_ = value;
    } else {
      teleop_max_w_ = value;
    }
    applied[key] = value;
  }
  if (applied.empty()) {
    ack(msg_id, false, "UNSUPPORTED",
      "可配置项仅 teleop_max_v / teleop_max_w", {{"task_id", task_id}});
    return;
  }
  ack(msg_id, true, "OK", "配置已生效",
    {{"applied", applied}, {"task_id", task_id}});
}

void RemoteBridge::cmd_localization_relocalize(
  const json & cmd, const json & payload, const std::string & msg_id,
  const std::string & task_id)
{
  json jx = get_field(payload, cmd, "x");
  json jy = get_field(payload, cmd, "y");
  if (!jx.is_number() || !jy.is_number()) {
    ack(msg_id, false, "BAD_ARGUMENT", "缺少数值型 x/y");
    return;
  }
  const double x = jx.get<double>();
  const double y = jy.get<double>();

  json jyaw = get_field(payload, cmd, "yaw");
  json jyaw_deg = get_field(payload, cmd, "yaw_deg");
  double yaw = 0.0;
  if (!jyaw.is_null()) {
    yaw = as_float(jyaw, 0.0);
  } else if (!jyaw_deg.is_null()) {
    yaw = as_float(jyaw_deg, 0.0) * M_PI / 180.0;
  }

  geometry_msgs::msg::PoseWithCovarianceStamped msg;
  msg.header.frame_id = get_str(payload, cmd, "frame_id", "map");
  msg.header.stamp = now();
  msg.pose.pose.position.x = x;
  msg.pose.pose.position.y = y;
  auto q = quat_from_yaw(yaw);
  msg.pose.pose.orientation.z = q.first;
  msg.pose.pose.orientation.w = q.second;
  // 0 协方差会被 AMCL 当成"完全确定"，给一个保守的对角值
  msg.pose.covariance[0] = 0.25;
  msg.pose.covariance[7] = 0.25;
  msg.pose.covariance[35] = 0.0685;
  initial_pose_pub_->publish(msg);
  ack(msg_id, true, "OK", "已下发初始位姿",
    {{"x", x}, {"y", y}, {"yaw_deg", yaw * 180.0 / M_PI}, {"task_id", task_id}});
}

// ============================================================================
// 网页人工播报
// ============================================================================

void RemoteBridge::cmd_voice_say(
  const json & cmd, const json & payload, const std::string & msg_id,
  const std::string & /*task_id*/)
{
  // 只转发、不自己合成：TTS 引擎和放音设备都在 cloud_gateway 那边
  // （它有 edge-tts + ffmpeg + 正确的 plughw 设备和对声卡的使用顺序），
  // 这里再实现一遍只会多一份竞态
  std::string text = get_str(payload, cmd, "text", "");
  if (text.empty()) {
    ack(msg_id, false, "BAD_ARGUMENT", "text 不能为空");
    return;
  }
  if (text.size() > 200) {
    // 200 字 ≈ 40 秒语音。再长大概率是误粘贴，且 TTS 请求会超时
    ack(msg_id, false, "BAD_ARGUMENT",
      "text 太长（" + std::to_string(text.size()) + " 字），上限 200 字");
    return;
  }
  if (!voice_say_pub_) {
    ack(msg_id, false, "NOT_READY", "voice_say_topic 未配置，网页播报不可用");
    return;
  }
  std_msgs::msg::String msg;
  msg.data = text;
  voice_say_pub_->publish(msg);
  ack(msg_id, true, "OK", "已发送到车上播报", {{"text", text}});
  // 网页不知道 TTS 是否成功（异步），先记一条事件让操作员看到自己的话
  event("voice_say", text, {{"source", "web"}});
}

// ============================================================================
// ROS 回调
// ============================================================================

void RemoteBridge::on_mode_state(const std_msgs::msg::String::ConstSharedPtr & msg)
{
  std::string text = msg->data;
  std::transform(text.begin(), text.end(), text.begin(),
    [](unsigned char c) {return std::tolower(c);});
  mode_ = text;
  mode_state_at_ = now_sec();
  // 上电首次同步：用户还没显式选过任务时，把整机初始模式当作基准并一次性
  // 锁定（置 user_set），之后被动广播不再覆盖——否则配了非空 teleop_mode 时，
  // 一次 teleop 广播就会把基准污染成 'teleop' 卡住
  if (!base_mode_user_set_ && !mode_.empty() && mode_ != "estop") {
    base_mode_ = mode_;
    base_mode_user_set_ = true;
  }
}

void RemoteBridge::on_nav_cancel(const std_msgs::msg::String::ConstSharedPtr & msg)
{
  if (!nav_goal_ && !wps_goal_) {
    return;
  }
  std::string reason = msg->data.empty() ? "未说明原因" : msg->data;
  RCLCPP_INFO(get_logger(), "收到导航撤销通知（%s），取消当前目标", reason.c_str());
  cancel_active_goal();
}

void RemoteBridge::on_voice_text(const std_msgs::msg::String::ConstSharedPtr & msg)
{
  // 只转发不动作：语音切模式由 cerberus_voice_cpp 自己调 mode_service 完成，
  // 这里纯粹是把文本搬上 MQTT 给前端看，避免同一句话触发两次
  std::string text = msg->data;
  if (!text.empty()) {
    event("voice", text);
  }
}

void RemoteBridge::on_voice_intent(const std_msgs::msg::String::ConstSharedPtr & msg)
{
  std::string text, mode;
  try {
    auto data = json::parse(msg->data);
    text = data.value("text", std::string{});
    mode = data.value("mode", std::string{});
  } catch (const std::exception &) {
    text = msg->data;
  }
  if (!text.empty() || !mode.empty()) {
    event("voice_cmd", text.empty() ? mode : text, {{"mode", mode}});
  }
}

void RemoteBridge::on_voice_status(const std_msgs::msg::String::ConstSharedPtr & msg)
{
  std::string state, text, mode;
  double window = 0.0;
  try {
    auto data = json::parse(msg->data);
    state = data.value("state", std::string{});
    text = data.value("text", std::string{});
    mode = data.value("mode", std::string{});
    if (data.contains("window")) {
      window = as_float(data["window"], 0.0);
    }
  } catch (const std::exception &) {
    state = msg->data;
  }
  if (!state.empty()) {
    event("voice_state", text.empty() ? state : text,
      {{"state", state}, {"mode", mode}, {"window", window}});
  }
}

void RemoteBridge::on_voice_level(const std_msgs::msg::String::ConstSharedPtr & msg)
{
  // 只缓存最新一帧，上报节奏跟 telemetry_interval 走。
  // 麦克风电平单独给面板画音量条：现场"叫不醒"时先看这是不是 0，
  // 是 0 就是硬件没收到（调 gain 无用），不是 0 才去调 VAD。
  try {
    auto data = json::parse(msg->data);
    std::lock_guard<std::mutex> lk(level_mutex_);
    voice_level_ = data;
    voice_level_at_ = wall_sec();
  } catch (const std::exception &) {
    // 解析不了就当没收到，别让一帧脏数据把面板的音量条卡死
  }
}

void RemoteBridge::on_voice_reply(const std_msgs::msg::String::ConstSharedPtr & msg)
{
  std::string text, source = "cloud";
  bool audio = false;
  try {
    auto data = json::parse(msg->data);
    text = data.value("text", std::string{});
    source = data.value("source", std::string{"cloud"});
    audio = data.value("audio", false);
  } catch (const std::exception &) {
    text = msg->data;
  }
  if (!text.empty()) {
    event("voice_reply", text, {{"source", source}, {"audio", audio}});
  }
}

void RemoteBridge::on_diagnostics(
  const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr & msg)
{
  // 必须只认 name 含 chassis 的那一段：/diagnostics 上有多路发布者
  // （chassis_driver、Nav2 lifecycle_manager、robot_localization ekf），
  // 各按自己节奏发整帧。若把"最后到达的那一帧"整体覆盖进缓存，
  // Nav2/ekf 帧一到就把 chassis 的 batt_* 键冲没，网页电压/电量随机变空
  const diagnostic_msgs::msg::DiagnosticStatus * chassis = nullptr;
  for (const auto & st : msg->status) {
    if (st.name.find("chassis") != std::string::npos) {
      chassis = &st;
      break;
    }
  }
  if (chassis == nullptr) {
    return;
  }
  diag_values_.clear();
  for (const auto & kv : chassis->values) {
    diag_values_[kv.key] = kv.value;
  }
  std::string state = diag_values_.count("state") ? diag_values_["state"] : "";
  std::transform(state.begin(), state.end(), state.begin(),
    [](unsigned char c) {return std::toupper(c);});
  bool flag_estop = false;
  if (diag_values_.count("flags")) {
    std::string flags = diag_values_["flags"];
    std::transform(flags.begin(), flags.end(), flags.begin(),
      [](unsigned char c) {return std::toupper(c);});
    flag_estop = flags.find("ESTOP") != std::string::npos;
  }
  std::string upper_msg = chassis->message;
  std::transform(upper_msg.begin(), upper_msg.end(), upper_msg.begin(),
    [](unsigned char c) {return std::toupper(c);});
  hardware_estop_ = (state == "ESTOP") || flag_estop ||
    (upper_msg.find("ESTOP") != std::string::npos);
  diag_level_ = static_cast<int>(chassis->level);
  diag_message_ = chassis->message;
}

void RemoteBridge::on_odom(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{
  // 只缓存最新一帧，上报节奏跟 telemetry_interval 走
  latest_odom_ = *msg;
  have_odom_ = true;
}

void RemoteBridge::on_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr & msg)
{
  double min_val = -1.0;
  int count = 0;
  for (float r : msg->ranges) {
    // 排除 NaN 与量程外
    if (std::isfinite(r) && r > msg->range_min && r < msg->range_max) {
      if (min_val < 0.0 || r < min_val) {
        min_val = r;
      }
      ++count;
    }
  }
  scan_min_ = min_val;
  scan_points_ = count;
  scan_seen_ = wall_sec();
  ++scan_count_;
}

// ============================================================================
// 模式 / 导航
// ============================================================================

bool RemoteBridge::mode_manager_alive() const
{
  return mode_state_at_ > 0.0 && now_sec() - mode_state_at_ < 3.0;
}

bool RemoteBridge::activate_mode(const std::string & mode)
{
  if (mode.empty()) {
    return false;
  }
  if (!mode_client_->service_is_ready()) {
    RCLCPP_DEBUG(get_logger(), "%s 不可用，跳过切模式 %s",
      mode_client_->get_service_name(), mode.c_str());
    return false;
  }
  auto req = std::make_shared<cerberus_msgs::srv::SetMode::Request>();
  req->mode = mode;
  // 这两个字段当前不被 mode_manager 使用（它按模式决定视觉开关），
  // 仍显式赋值，避免以后改成读取时行为不确定
  req->vision_enabled = false;
  req->enable_classes.clear();

  mode_client_->async_send_request(req,
    [this, mode](rclcpp::Client<cerberus_msgs::srv::SetMode>::SharedFuture fut) {
      try {
        auto resp = fut.get();
        if (resp->success) {
          mode_ = mode;
        }
        event("mode_result", resp->message,
      {{"mode", mode}, {"success", resp->success}});
      } catch (const std::exception & exc) {
        event("mode_error", exc.what(), {{"mode", mode}});
      }
    });
  return true;
}

bool RemoteBridge::cancel_active_goal()
{
  std::lock_guard<std::mutex> lock(goal_mutex_);
  bool any = false;
  if (nav_goal_) {
    nav_client_->async_cancel_goal(nav_goal_);
    nav_goal_.reset();
    any = true;
  }
  if (wps_goal_) {
    wps_client_->async_cancel_goal(wps_goal_);
    wps_goal_.reset();
    any = true;
  }
  active_kind_.clear();
  return any;
}

void RemoteBridge::send_nav_goal(
  const geometry_msgs::msg::PoseStamped & pose, const std::string & msg_id,
  const std::string & task_id, const std::string & summary)
{
  if (!nav_client_->action_server_is_ready()) {
    ack(msg_id, false, "NOT_READY", "/navigate_to_pose action 未就绪（Nav2 未启动？）");
    return;
  }
  last_nav_pose_ = pose;
  have_last_nav_ = true;
  have_last_wps_ = false;
  paused_ = false;

  NavigateToPose::Goal goal;
  goal.pose = pose;

  auto opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  opts.goal_response_callback =
    [this, task_id](const GoalHandleNav::SharedPtr & handle) {
      if (!handle) {
        event("goal_rejected", "Nav2 拒绝了目标",
          {{"goal_kind", "nav"}, {"task_id", task_id}});
        return;
      }
      {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        nav_goal_ = handle;
        active_kind_ = "nav";
      }
      // 字段名必须是 goal_kind：event 的第一个形参叫 kind（事件类型），
      // 写成 kind=kind 会把事件类型覆盖掉
      event("goal_started", "导航开始",
      {{"goal_kind", "nav"}, {"task_id", task_id}});
    };
  opts.result_callback =
    [this, task_id](const GoalHandleNav::WrappedResult & result) {
      const std::string name = goal_status_name(result.code);
      {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        nav_goal_.reset();
        active_kind_.clear();
      }
      event("goal_finished", "导航结束：" + name,
      {{"goal_kind", "nav"}, {"status", name}, {"task_id", task_id}});
    };

  nav_client_->async_send_goal(goal, opts);
  ack(msg_id, true, "ACCEPTED", "已提交：" + summary, {{"task_id", task_id}});
}

void RemoteBridge::send_waypoints_goal(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses, int loops,
  const std::string & msg_id, const std::string & task_id,
  const std::string & summary)
{
  if (!wps_client_->action_server_is_ready()) {
    ack(msg_id, false, "NOT_READY", "/follow_waypoints action 未就绪（Nav2 未启动？）");
    return;
  }
  last_wps_poses_ = poses;
  last_wps_loops_ = loops;
  have_last_wps_ = true;
  have_last_nav_ = false;
  paused_ = false;

  FollowWaypoints::Goal goal;
  goal.poses = poses;
  // Humble 的 FollowWaypoints.Goal 只有 poses 一个字段。Python 版用 hasattr
  // 探测 number_of_loops / stop_on_failure（Iron+ 才有），这里直接不给，
  // 循环次数与失败策略由 Nav2 服务端参数决定。
  (void)loops;

  auto opts = rclcpp_action::Client<FollowWaypoints>::SendGoalOptions();
  opts.goal_response_callback =
    [this, task_id](const GoalHandleWps::SharedPtr & handle) {
      if (!handle) {
        event("goal_rejected", "Nav2 拒绝了目标",
          {{"goal_kind", "wps"}, {"task_id", task_id}});
        return;
      }
      {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        wps_goal_ = handle;
        active_kind_ = "wps";
      }
      event("goal_started", "导航开始",
      {{"goal_kind", "wps"}, {"task_id", task_id}});
    };
  opts.result_callback =
    [this, task_id](const GoalHandleWps::WrappedResult & result) {
      const std::string name = goal_status_name(result.code);
      {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        wps_goal_.reset();
        active_kind_.clear();
      }
      event("goal_finished", "导航结束：" + name,
      {{"goal_kind", "wps"}, {"status", name}, {"task_id", task_id}});
    };

  wps_client_->async_send_goal(goal, opts);
  ack(msg_id, true, "ACCEPTED", "已提交：" + summary, {{"task_id", task_id}});
}

bool RemoteBridge::call_set_bool(
  const rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr & client,
  bool value, const std::string & name)
{
  // 返回 false 表示服务没起，调用方负责回 ack 并保持本地状态不变
  if (!client->service_is_ready()) {
    return false;
  }
  auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
  req->data = value;
  client->async_send_request(req,
    [this, name](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture fut) {
      try {
        auto resp = fut.get();
        event("service_result",
          resp->message.empty() ? (resp->success ? "完成" : "失败") : resp->message,
      {{"service", name}, {"success", resp->success}});
      } catch (const std::exception & exc) {
        event("service_error", name + ": " + exc.what());
      }
    });
  return true;
}

bool RemoteBridge::call_trigger(
  const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client,
  const std::string & name)
{
  if (!client->service_is_ready()) {
    return false;
  }
  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  client->async_send_request(req,
    [this, name](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture fut) {
      try {
        auto resp = fut.get();
        event("service_result",
          resp->message.empty() ? (resp->success ? "完成" : "失败") : resp->message,
      {{"service", name}, {"success", resp->success}});
      } catch (const std::exception & exc) {
        event("service_error", name + ": " + exc.what());
      }
    });
  return true;
}

// ============================================================================
// 遥测
// ============================================================================

json RemoteBridge::pose_payload() const
{
  if (!have_odom_) {
    return nullptr;
  }
  const auto & pose = latest_odom_.pose.pose;
  const auto & tw = latest_odom_.twist.twist;
  auto r2 = [](double v) {return std::round(v * 100.0) / 100.0;};
  auto r1 = [](double v) {return std::round(v * 10.0) / 10.0;};
  return json{
    {"x", r2(pose.position.x)},
    {"y", r2(pose.position.y)},
    {"yaw", r1(2.0 * std::atan2(pose.orientation.z, pose.orientation.w) *
      180.0 / M_PI)},
    {"vx", r2(tw.linear.x)},
    {"wz", r2(tw.angular.z)},
  };
}

json RemoteBridge::voice_level_payload()
{
  std::lock_guard<std::mutex> lk(level_mutex_);
  if (voice_level_.is_null() || wall_sec() - voice_level_at_ > 2.0) {
    return nullptr;   // 超过 2s 没更新就当没有（语音节点没起/挂了）
  }
  return voice_level_;
}

json RemoteBridge::sensors_payload()
{
  const double now = wall_sec();
  if (now - scan_window_ >= 2.0 && scan_window_ > 0.0) {
    scan_hz_ = std::round(scan_count_ / (now - scan_window_) * 10.0) / 10.0;
    scan_count_ = 0;
    scan_window_ = now;
  }
  return json{
    {"scan_hz", scan_hz_},
    {"scan_min_m", scan_min_ < 0.0 ? json(nullptr) :
      json(std::round(scan_min_ * 100.0) / 100.0)},
    {"scan_points", scan_points_},
    {"scan_age_s", scan_seen_ > 0.0 ?
      json(std::round((now - scan_seen_) * 10.0) / 10.0) : json(nullptr)},
  };
}

void RemoteBridge::publish_telemetry()
{
  const std::string iface = read_default_iface();
  double mem_total = 0.0, mem_used = 0.0;
  const bool have_mem = read_mem(mem_total, mem_used);
  const double disk_pct = read_disk_used_pct();
  const double load1 = read_load1();

  // 真实 CPU 占用率：load1 是"可运行任务数"，40 个节点/900+ 线程下会远大于
  // 核数，拿它除核数当占用率会显示成 150%+ 的假过载
  unsigned long long cur_total = 0, cur_idle = 0;
  json busy_pct = nullptr;
  if (read_cpu_times(cur_total, cur_idle)) {
    if (have_cpu_prev_ && cur_total > cpu_prev_total_) {
      const double d_total = static_cast<double>(cur_total - cpu_prev_total_);
      const double d_idle = static_cast<double>(cur_idle - cpu_prev_idle_);
      busy_pct = std::round((100.0 * (1.0 - d_idle / d_total)) * 10.0) / 10.0;
    }
    cpu_prev_total_ = cur_total;
    cpu_prev_idle_ = cur_idle;
    have_cpu_prev_ = true;
  }

  json power = nullptr;
  json chassis = nullptr;
  if (!diag_values_.empty()) {
    auto getv = [this](const char * k) -> std::string {
        auto it = diag_values_.find(k);
        return it == diag_values_.end() ? std::string{} : it->second;
      };
    json batt_v = num_or_null(getv("batt_v"), false);
    if (batt_v.is_number()) {
      batt_v = std::round(batt_v.get<double>() * 100.0) / 100.0;
    }
    power = json{
      {"batt_mv", num_or_null(getv("batt_mv"), true)},
      {"batt_v", batt_v},
      {"batt_pct", num_or_null(getv("batt_pct"), true)},
    };
    std::string link = getv("link_alive");
    std::transform(link.begin(), link.end(), link.begin(),
      [](unsigned char c) {return std::tolower(c);});
    auto str_or_null = [](const std::string & s) -> json {
        return s.empty() ? json(nullptr) : json(s);
      };
    chassis = json{
      {"state", str_or_null(getv("state"))},
      {"flags", str_or_null(getv("flags"))},
      {"fault_code", str_or_null(getv("fault_code"))},
      {"reset_reason", str_or_null(getv("reset_reason"))},
      {"link_alive", link == "true"},
      {"us_age_ms", num_or_null(getv("us_age_ms"), true)},
      {"imu_age_ms", num_or_null(getv("imu_age_ms"), true)},
      {"gps_fix", num_or_null(getv("gps_fix"), true)},
      {"gps_sat", num_or_null(getv("gps_sat"), true)},
      {"speed_left_mmps", num_or_null(getv("speed_left_mmps"), true)},
      {"speed_right_mmps", num_or_null(getv("speed_right_mmps"), true)},
      {"level", diag_level_},
      {"message", diag_message_},
    };
  }
  // 还没收到过诊断帧时 power/chassis 为 null（底盘驱动没起来或话题名不匹配）

  const std::string cell_ip = read_cellular_ip();
  json payload{
    {"device_id", device_id_},
    {"ts", wall_sec()},
    {"mqtt_connected", mqtt_->is_connected()},
    {"mode", mode_},
    {"estop", estop_ || hardware_estop_},
    {"teleop", teleop_},
    {"paused", paused_},
    {"active_goal", active_kind_.empty() ? json(nullptr) : json(active_kind_)},
    {"pose", pose_payload()},
    {"sensors", sensors_payload()},
    {"voice_level", voice_level_payload()},
    {"power", power},
    {"chassis", chassis},
    {"net", json{
        {"iface", iface},
        {"ip", read_iface_ip(iface)},
        {"cellular", !cell_ip.empty()},
        {"cellular_ip", cell_ip},
      }},
    {"cpu", json{
        {"load1", load1 < 0.0 ? json(nullptr) :
          json(std::round(load1 * 100.0) / 100.0)},
        {"cores", cpu_count()},
        {"busy_pct", busy_pct},
        {"procs_running", read_procs_running()},
        {"temp_c", read_temp_c() < 0.0 ? json(nullptr) :
          json(std::round(read_temp_c() * 10.0) / 10.0)},
      }},
    {"mem", json{
        {"total_mb", have_mem ? json(std::round(mem_total * 10.0) / 10.0) :
          json(nullptr)},
        {"used_pct", have_mem ? json(std::round(mem_used * 10.0) / 10.0) :
          json(nullptr)},
      }},
    {"disk_used_pct", disk_pct < 0.0 ? json(nullptr) :
      json(std::round(disk_pct * 10.0) / 10.0)},
  };
  mqtt_->publish(topic_telemetry_, payload.dump());
}

}  // namespace cerberus_monitor_cpp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<cerberus_monitor_cpp::RemoteBridge>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
