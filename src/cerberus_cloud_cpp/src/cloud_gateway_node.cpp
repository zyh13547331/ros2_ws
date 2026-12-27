// 云端咨询/意图网关：唤醒窗口内的非指令文本 -> 云端 /chat 或 /ask -> 播报/执行 actions。
#include "cerberus_cloud_cpp/cloud_gateway_node.hpp"

#include <algorithm>
#include <cctype>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>
#include <stdexcept>

#include <nlohmann/json.hpp>

namespace cerberus_cloud_cpp
{
namespace
{
using json = nlohmann::json;

std::string gen_session_id()
{
  // 12 位十六进制。不要求和 Python 的 uuid4 一致，只要每次唤醒唯一即可。
  static std::mt19937_64 rng(std::random_device{}());
  std::uniform_int_distribution<uint64_t> dist;
  char buf[16];
  std::snprintf(buf, sizeof(buf), "%012llx",
    static_cast<unsigned long long>(dist(rng) & 0xFFFFFFFFFFFFULL));
  return buf;
}

std::string trim(const std::string & s)
{
  const auto b = s.find_first_not_of(" \t\r\n");
  if (b == std::string::npos) {
    return {};
  }
  const auto e = s.find_last_not_of(" \t\r\n");
  return s.substr(b, e - b + 1);
}

std::string upper(std::string s)
{
  std::transform(
    s.begin(), s.end(), s.begin(),
    [](unsigned char c) {return static_cast<char>(std::toupper(c));});
  return s;
}

std::string join_url(const std::string & base, const std::string & path)
{
  if (path.empty()) {
    return base;
  }
  if (path.front() == '/') {
    return base + path;
  }
  return base + "/" + path;
}

bool write_file(const std::string & path, const std::string & data)
{
  std::ofstream f(path, std::ios::binary);
  if (!f) {
    return false;
  }
  f << data;
  return static_cast<bool>(f);
}

int curl_post(const std::string & url, const std::string & body_path,
  double timeout_s, std::string & out, std::string & http_code)
{
  // 【SV-10】旧实现用 popen 拼 shell 命令：cloud_url 一旦含引号/'$()'/超长
  // 会被 shell 解释或 cmd[2048] 静默截断 → 命令注入/畸形命令。
  // 改为 fork/execvp 参数数组，完全绕过 shell，并对 URL 长度做校验。
  const std::string resp_path = "/tmp/cloud_http_resp.json";
  std::remove(resp_path.c_str());
  if (url.empty() || url.size() > 1024) {
    return -1;
  }
  char max_time_arg[32];
  std::snprintf(max_time_arg, sizeof(max_time_arg), "%.1f", timeout_s);
  char write_out_arg[64];
  std::snprintf(write_out_arg, sizeof(write_out_arg), "%%{http_code}");

  std::vector<std::string> argv = {
    "curl", "-sS",
    "--max-time", max_time_arg,
    "-o", resp_path,
    "-w", write_out_arg,
    "-X", "POST",
    "-H", "Content-Type: application/json",
    "--data-binary", "@" + body_path,
    url,
  };

  int pipefd[2];
  if (::pipe(pipefd) != 0) {
    return -1;
  }
  const pid_t pid = ::fork();
  if (pid < 0) {
    ::close(pipefd[0]);
    ::close(pipefd[1]);
    return -1;
  }
  if (pid == 0) {
    ::close(pipefd[0]);
    ::dup2(pipefd[1], STDOUT_FILENO);
    ::dup2(pipefd[1], STDERR_FILENO);
    ::close(pipefd[1]);
    std::vector<char *> cargv;
    cargv.reserve(argv.size() + 1);
    for (auto & a : argv) {
      cargv.push_back(const_cast<char *>(a.c_str()));
    }
    cargv.push_back(nullptr);
    ::execvp("curl", cargv.data());
    _exit(127);
  }
  ::close(pipefd[1]);
  out.clear();
  http_code.clear();
  char buf[1024];
  ssize_t n = 0;
  while ((n = ::read(pipefd[0], buf, sizeof(buf))) > 0) {
    http_code.append(buf, static_cast<size_t>(n));
  }
  ::close(pipefd[0]);
  int status = 0;
  ::waitpid(pid, &status, 0);
  if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
    return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
  }
  http_code = trim(http_code);
  std::ifstream in(resp_path, std::ios::binary);
  if (in) {
    in.seekg(0, std::ios::end);
    const auto size = in.tellg();
    if (size > 0) {
      out.resize(static_cast<size_t>(size));
      in.seekg(0, std::ios::beg);
      in.read(&out[0], size);
    }
  }
  std::remove(resp_path.c_str());
  return 0;
}

}  // namespace

double CloudGatewayNode::mono_s()
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

CloudGatewayNode::CloudGatewayNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("cloud_gateway", options)
{
  params_ = load_cloud_params(*this);

  if (!params_.enabled) {
    RCLCPP_INFO(get_logger(), "cloud gateway disabled（enabled=false，直接退出）");
    // 与 Python 版一致：不启用时节点直接结束，不留空转进程
    running_ = false;
    return;
  }

  audio_ = std::make_unique<AudioPlayer>(this, params_);

  status_sub_ = create_subscription<std_msgs::msg::String>(
    "/cerberus/voice/status", 10,
    [this](const std_msgs::msg::String & msg) {on_status(msg);});
  reply_pub_ = create_publisher<std_msgs::msg::String>(
    "/cerberus/voice/reply", 10);
  state_pub_ = create_publisher<std_msgs::msg::String>(
    "/cerberus/voice/gateway_state", 10);
  cmd_pub_ = create_publisher<std_msgs::msg::String>(
    params_.local_cmd_topic, 10);

  if (!params_.say_topic.empty()) {
    say_sub_ = create_subscription<std_msgs::msg::String>(
      params_.say_topic, 10,
      [this](const std_msgs::msg::String & msg) {on_say(msg);});
  }

  mode_sub_ = create_subscription<std_msgs::msg::String>(
    params_.mode_topic, 10,
    [this](const std_msgs::msg::String & msg) {on_mode_state(msg);});
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    params_.odom_topic, 10,
    [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
      if (msg) {
        on_odom(*msg);
      }
    });
  if (!params_.odom_fallback_topic.empty() &&
    params_.odom_fallback_topic != params_.odom_topic)
  {
    odom_fallback_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      params_.odom_fallback_topic, 10,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        if (msg) {
          on_odom(*msg);
        }
      });
  }
  battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
    params_.battery_topic, 10,
    [this](sensor_msgs::msg::BatteryState::ConstSharedPtr msg) {
      if (msg) {
        on_battery(*msg);
      }
    });
  diag_sub_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    params_.diagnostics_topic, 10,
    [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
      if (msg) {
        on_diagnostics(*msg);
      }
    });
  feedback_sub_ = create_subscription<std_msgs::msg::String>(
    "/cerberus/remote/feedback", 10,
    [this](const std_msgs::msg::String & msg) {on_feedback(msg);});

  if (!params_.maps_dir.empty()) {
    map_info_ = load_map_info(params_.maps_dir);
  }
  map_info_at_ = mono_s();

  watchdog_timer_ = create_wall_timer(
    std::chrono::seconds(1), [this]() {watchdog();});

  consult_thread_ = std::thread([this]() {consult_worker();});
  if (!params_.say_topic.empty()) {
    say_thread_ = std::thread([this]() {say_worker();});
  }

  RCLCPP_INFO(
    get_logger(),
    "cloud gateway started: api=%s chat=%s timeout=%.1fs offline_wav=%s",
    params_.cloud_url.empty() ? "(未配置)" : params_.cloud_url.c_str(),
    params_.chat_enabled ? params_.chat_path.c_str() : "(禁用)",
    params_.timeout_s,
    params_.offline_wav.empty() ? "(无)" : params_.offline_wav.c_str());
}

CloudGatewayNode::~CloudGatewayNode()
{
  running_ = false;
  wake_cv_.notify_all();
  if (consult_thread_.joinable()) {
    consult_thread_.join();
  }
  // say 线程靠条件变量唤醒，这里塞一个空串让它退出循环
  {
    std::lock_guard<std::mutex> lock(say_mutex_);
    say_queue_.clear();
    say_queue_.push_back(SayItem{});
  }
  say_cv_.notify_all();
  if (say_thread_.joinable()) {
    say_thread_.join();
  }
}

// ------------------------------------------------------------------ 上下文回填

void CloudGatewayNode::on_mode_state(const std_msgs::msg::String & msg)
{
  std::string text = trim(msg.data);
  std::transform(
    text.begin(), text.end(), text.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  std::lock_guard<std::mutex> lock(ctx_mutex_);
  mode_ = text;
}

void CloudGatewayNode::on_odom(const nav_msgs::msg::Odometry & msg)
{
  std::lock_guard<std::mutex> lock(ctx_mutex_);
  pose_x_ = msg.pose.pose.position.x;
  pose_y_ = msg.pose.pose.position.y;
  have_pose_ = std::isfinite(pose_x_) && std::isfinite(pose_y_);
}

void CloudGatewayNode::on_battery(const sensor_msgs::msg::BatteryState & msg)
{
  std::lock_guard<std::mutex> lock(ctx_mutex_);
  if (std::isfinite(msg.percentage)) {
    battery_pct_ = msg.percentage * 100.0;
    have_battery_ = true;
  }
  if (std::isfinite(msg.voltage)) {
    battery_v_ = msg.voltage;
  }
}

void CloudGatewayNode::on_diagnostics(
  const diagnostic_msgs::msg::DiagnosticArray & msg)
{
  const diagnostic_msgs::msg::DiagnosticStatus * chassis = nullptr;
  for (const auto & st : msg.status) {
    if (st.name.find("chassis") != std::string::npos) {
      chassis = &st;
      break;
    }
  }
  if (chassis == nullptr) {
    return;
  }
  std::string state, flags;
  for (const auto & kv : chassis->values) {
    if (kv.key == "state") {
      state = upper(kv.value);
    } else if (kv.key == "flags") {
      flags = upper(kv.value);
    }
  }
  const std::string message = upper(chassis->message);
  const bool estop = (state == "ESTOP") ||
    flags.find("ESTOP") != std::string::npos ||
    message.find("ESTOP") != std::string::npos;
  std::lock_guard<std::mutex> lock(ctx_mutex_);
  estop_ = estop;
}

void CloudGatewayNode::update_map_info()
{
  const double now = mono_s();
  if (now - map_info_at_ < 5.0) {
    return;
  }
  MapInfo info = load_map_info(params_.maps_dir);
  std::lock_guard<std::mutex> lock(ctx_mutex_);
  map_info_ = std::move(info);
  map_info_at_ = now;
}

nlohmann::json CloudGatewayNode::build_context(const std::string & /*text*/)
{
  json ctx = json::object();
  {
    std::lock_guard<std::mutex> lock(ctx_mutex_);
    ctx["mode"] = mode_;
    ctx["estop"] = estop_;
    if (have_pose_) {
      ctx["pose"] = json{{"x", pose_x_}, {"y", pose_y_}};
    } else {
      ctx["pose"] = nullptr;
    }
    if (have_battery_) {
      ctx["battery"] = std::round(battery_pct_ * 10.0) / 10.0;
    } else {
      ctx["battery"] = nullptr;
    }
    if (battery_v_ > 0.0) {
      ctx["battery_v"] = std::round(battery_v_ * 100.0) / 100.0;
    }
    ctx["last_poi"] = last_poi_;
    if (!map_info_.default_map.empty()) {
      ctx["map"] = map_info_.default_map;
    }
    json pois = json::array();
    std::vector<std::string> seen;
    for (const auto & p : map_info_.pois) {
      if (!map_info_.default_map.empty() && p.map != map_info_.default_map) {
        continue;
      }
      if (std::find(seen.begin(), seen.end(), p.name) == seen.end()) {
        seen.push_back(p.name);
        pois.push_back(p.name);
      }
    }
    ctx["pois"] = pois;
  }
  {
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    if (last_feedback_.valid) {
      const double now_s = get_clock()->now().seconds();
      const double age = now_s - last_feedback_.ts;
      ctx["last_action"] = {
        {"command_type", last_feedback_.command_type},
        {"poi", last_feedback_.poi_name},
        {"status", last_feedback_.status},
        {"ok", last_feedback_.ok},
        {"message", last_feedback_.message},
        {"age_s", age < 0.0 ? 0.0 : age},
      };
    }
  }
  return ctx;
}

PolicyContext CloudGatewayNode::policy_context()
{
  PolicyContext c;
  std::lock_guard<std::mutex> lock(ctx_mutex_);
  c.mode = mode_;
  c.estop = estop_;
  c.have_pose = have_pose_;
  c.x = pose_x_;
  c.y = pose_y_;
  c.last_poi = last_poi_;
  return c;
}

// ------------------------------------------------------------------ 窗口状态

void CloudGatewayNode::on_status(const std_msgs::msg::String & msg)
{
  json data;
  try {
    data = json::parse(msg.data);
  } catch (const std::exception &) {
    return;
  }
  if (!data.is_object()) {
    return;
  }
  const std::string state = data.value("state", "");
  std::string text = trim(data.value("text", ""));
  RCLCPP_INFO(
    get_logger(), "收到语音状态：state=%s text=%s",
    state.c_str(), text.substr(0, 40).c_str());

  const double now = mono_s();

  if (state == "awake") {
    const double window = data.value("window", 6.0);
    std::lock_guard<std::mutex> lock(state_mutex_);
    window_open_ = true;
    // 比节点窗口略宽，防边界丢句
    window_deadline_ = now + (window > 0.0 ? window : 6.0) + 2.0;
    // 会话：距上次提问太久则换新 session（云端按 session 记多轮）
    if (now - session_last_ > params_.session_ttl || session_.empty()) {
      session_ = gen_session_id();
    }
  } else if (state == "cmd" || state == "idle") {
    std::lock_guard<std::mutex> lock(state_mutex_);
    // 本地命令（例如停下/取消）打断待确认动作；会话模式下 cmd 不关窗，
    // 只有 idle 才代表语音会话结束。
    confirm_active_ = false;
    confirm_actions_.clear();
    if (state == "idle") {
      window_open_ = false;
    }
  } else if (state == "consult" && !text.empty()) {
    bool open = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      open = window_open_;
      if (open) {
        const double window = data.value("window", 6.0);
        window_deadline_ = std::max(
          window_deadline_, now + (window > 0.0 ? window : 6.0) + 2.0);
      }
    }
    if (!open || params_.cloud_url.empty()) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(wake_mutex_);
      pending_ = text;
      has_pending_ = true;
    }
    wake_cv_.notify_one();
    std::lock_guard<std::mutex> lock(state_mutex_);
    session_last_ = now;
  }
  // thinking / speaking 是展示状态，不改窗口
}

void CloudGatewayNode::watchdog()
{
  // 节点侧超时发 idle 之前，这里先按 deadline 兜底关窗（节点挂了也不悬着）
  double now = mono_s();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (window_open_ && now > window_deadline_) {
      window_open_ = false;
    }
    if (confirm_active_ && now > confirm_deadline_) {
      confirm_active_ = false;
      confirm_actions_.clear();
    }
  }
  // 【SV-7】pending 表加 TTL（300s）：回执丢了不能永久泄漏
  {
    constexpr double kPendingTtlS = 300.0;
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    for (auto it = pending_by_msg_.begin(); it != pending_by_msg_.end();) {
      if (now - it->second.created_at > kPendingTtlS) {
        pending_by_task_.erase(it->second.task_id);
        it = pending_by_msg_.erase(it);
      } else {
        ++it;
      }
    }
    for (auto it = pending_by_task_.begin(); it != pending_by_task_.end();) {
      if (now - it->second.created_at > kPendingTtlS) {
        it = pending_by_task_.erase(it);
      } else {
        ++it;
      }
    }
  }
}

// ------------------------------------------------------------------ 网页人工播报

void CloudGatewayNode::on_say(const std_msgs::msg::String & msg)
{
  std::string text = trim(msg.data);
  if (text.empty()) {
    return;
  }

  std::lock_guard<std::mutex> lock(say_mutex_);
  // 连续点发送会把队列堆满，老的播报已经没意义了，丢掉最旧的
  while (say_queue_.size() > 4) {
    say_queue_.pop_front();
  }
  say_queue_.push_back(SayItem{text, "web"});
  say_cv_.notify_all();
}

void CloudGatewayNode::say_worker()
{
  while (running_) {
    std::string text;
    std::string source;
    {
      std::unique_lock<std::mutex> lock(say_mutex_);
      // 【SV-8】say_worker 用 say_cv_（配 say_mutex_），不再与 consult_worker
      // 共用 wake_cv_（那是配 wake_mutex_ 的）；同一 cv 配两把锁是 UB。
      say_cv_.wait_for(lock, std::chrono::milliseconds(200), [this]() {
          return !running_ || !say_queue_.empty();
        });
      if (!say_queue_.empty()) {
        text = say_queue_.front().text;
        source = say_queue_.front().source;
        say_queue_.pop_front();
      }
    }
    if (text.empty()) {
      if (!running_) {
        break;
      }
      continue;
    }

    publish_gateway_state("speaking", text);
    bool played = false;
    try {
      played = audio_->say(text);
    } catch (const std::exception & exc) {
      RCLCPP_WARN(get_logger(), "网页播报失败：%s", exc.what());
    }
    // 合成失败也要让网页看到，否则操作员以为按了没反应
    publish_reply(text, played ? source : source + "-tts-failed", played);
  }
}

// ------------------------------------------------------------------ 动作执行

bool CloudGatewayNode::execute_action(const ActionDecision & decision)
{
  if (!cmd_pub_) {
    return false;
  }
  const unsigned long seq = ++local_seq_;
  // msg_id 带上时间：remote_bridge 的幂等 seen_ 缓存跨进程保留，重启网关后
  // 如果又从 voice-cloud-1 开始，会被当“重复命令”直接忽略（连 ack 都没有）。
  const long long stamp_ms = static_cast<long long>(
    get_clock()->now().nanoseconds() / 1000000LL);
  const std::string msg_id =
    "voice-cloud-" + std::to_string(stamp_ms) + "-" + std::to_string(seq);
  // task_id 也要唯一：以前一个回合的多个 action 会共用同一个时间戳 task_id，
  // 动作回执按 task_id 匹配 goal_finished 时就会张冠李戴。
  const std::string task_id =
    "voice-cloud-t" + std::to_string(stamp_ms) + "-" + std::to_string(seq);
  {
    PendingAction p;
    p.msg_id = msg_id;
    p.task_id = task_id;
    p.command_type = decision.command_type;
    p.poi_name = decision.poi_name;
    p.created_at = mono_s();
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    pending_by_msg_[msg_id] = p;
    pending_by_task_[task_id] = p;
  }
  const std::string env = build_local_command_envelope(
    decision, msg_id, task_id, get_clock()->now().seconds());
  std_msgs::msg::String msg;
  msg.data = env;
  cmd_pub_->publish(msg);

  if (decision.command_type == "nav.goto_poi" && !decision.poi_name.empty()) {
    std::lock_guard<std::mutex> lock(ctx_mutex_);
    last_poi_ = decision.poi_name;
  }
  RCLCPP_INFO(
    get_logger(), "执行云端动作：%s payload=%s msg_id=%s",
    decision.command_type.c_str(), decision.payload.dump().c_str(),
    msg_id.c_str());
  return true;
}

void CloudGatewayNode::handle_actions(ChatResult & res)
{
  if (!res.actions.is_array() || res.actions.empty()) {
    return;
  }
  const PolicyContext ctx = policy_context();
  MapInfo maps;
  {
    std::lock_guard<std::mutex> lock(ctx_mutex_);
    maps = map_info_;
  }

  std::vector<ActionDecision> confirm_list;
  std::vector<std::string> rejects;
  int executed = 0;
  for (const auto & action : res.actions) {
    ActionDecision d = evaluate_action(
      action, ctx, maps, params_.confirm_required, params_.confirm_distance_m);
    if (!d.accepted) {
      rejects.push_back(d.reject_reason);
      continue;
    }
    if (d.need_confirm) {
      confirm_list.push_back(std::move(d));
    } else {
      execute_action(d);
      ++executed;
    }
  }

  if (!confirm_list.empty()) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    confirm_actions_ = confirm_list;
    confirm_active_ = true;
    confirm_deadline_ = mono_s() + params_.confirm_timeout_s;
    const std::string prompt =
      "需要你确认后再执行，说“确认”继续，说“取消”就算了。";
    if (res.reply.empty()) {
      res.reply = prompt;
    } else {
      res.reply += " " + prompt;
    }
    if (res.speak.empty()) {
      res.speak = res.reply;
    } else {
      res.speak += " " + prompt;
    }
  }

  if (res.reply.empty() && res.speak.empty() && executed > 0) {
    res.reply = "好的。";
  }
  if (!rejects.empty()) {
    std::string joined;
    for (const auto & r : rejects) {
      if (!joined.empty()) {
        joined += "；";
      }
      joined += r;
    }
    const std::string note = "（已忽略：" + joined + "）";
    if (res.reply.empty()) {
      res.reply = note;
    } else {
      res.reply += " " + note;
    }
    if (res.speak.empty()) {
      res.speak = res.reply;
    } else {
      res.speak += " " + note;
    }
  }
}

void CloudGatewayNode::flush_confirmed()
{
  std::vector<ActionDecision> actions;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    actions.swap(confirm_actions_);
    confirm_active_ = false;
  }
  for (const auto & d : actions) {
    execute_action(d);
  }
}

void CloudGatewayNode::clear_pending_confirm()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  confirm_actions_.clear();
  confirm_active_ = false;
}

// ------------------------------------------------------------------ 动作回执
//
// remote_bridge 每次 ack()/event() 除了 MQTT 还会在 /cerberus/remote/feedback
// 发一份同内容的 ROS JSON（type=ack|event）。本节点靠它知道云端下发的动作
// 到底有没有被接受、导航到没到：
//   ack(ok=false)        -> 失败，直接播报原因
//   goal_finished        -> SUCCEEDED 播“到啦…”、ABORTED 播失败、CANCELED 不播
//   goal_rejected        -> 播“导航没能开始”
// 结果同时记入 last_feedback_，下一次 /chat 的 context 带 last_action。

void CloudGatewayNode::record_feedback(
  const PendingAction & pending, bool ok, const std::string & status,
  const std::string & message)
{
  std::lock_guard<std::mutex> lock(feedback_mutex_);
  ActionFeedback f;
  f.valid = true;
  f.ok = ok;
  f.command_type = pending.command_type;
  f.poi_name = pending.poi_name;
  f.status = status;
  f.message = message;
  f.ts = get_clock()->now().seconds();
  last_feedback_ = f;
}

void CloudGatewayNode::announce_feedback(const std::string & text)
{
  // 不在这里直接 aplay（这是 executor 回调，会卡住 on_status）——
  // 丢进 say_worker 的队列，由它去借麦、播报、发 /cerberus/voice/reply。
  std::lock_guard<std::mutex> lock(say_mutex_);
  while (say_queue_.size() > 4) {
    say_queue_.pop_front();
  }
  say_queue_.push_back(SayItem{text, "cloud"});
  say_cv_.notify_all();
}

void CloudGatewayNode::on_feedback(const std_msgs::msg::String & msg)
{
  json data;
  try {
    data = json::parse(msg.data);
  } catch (const std::exception &) {
    return;
  }
  if (!data.is_object()) {
    return;
  }
  const std::string type = data.value("type", "");

  if (type == "ack") {
    const std::string msg_id = data.value("msg_id", "");
    PendingAction p;
    bool found = false;
    {
      std::lock_guard<std::mutex> lock(feedback_mutex_);
      auto it = pending_by_msg_.find(msg_id);
      if (it != pending_by_msg_.end()) {
        p = it->second;
        found = true;
      }
    }
    if (!found) {
      return;                  // 不是云端本节点发的动作（网页/其它来源）
    }
    const bool ok = data.value("ok", false);
    const std::string code = data.value("code", "");
    const std::string message = data.value("message", "");
    RCLCPP_INFO(
      get_logger(), "动作回执 ack：%s %s %s",
      p.command_type.c_str(), code.c_str(), message.c_str());
    if (!ok) {
      {
        std::lock_guard<std::mutex> lock(feedback_mutex_);
        pending_by_msg_.erase(msg_id);
        pending_by_task_.erase(p.task_id);
      }
      record_feedback(p, false, code.empty() ? "FAILED" : code, message);
      std::string text = "刚才的操作没成功";
      if (!message.empty()) {
        text += "：" + message;
      }
      announce_feedback(text);
    } else {
      // ACCEPTED —— 记下“已受理”，真正的结果等 goal_finished 事件
      record_feedback(p, true, code.empty() ? "ACCEPTED" : code, message);
      const bool expects_goal =
        p.command_type == "nav.goto_poi" ||
        p.command_type == "nav.goto_indoor" ||
        p.command_type == "nav.waypoints";
      if (!expects_goal) {
        // 切模式/跟随/取消这类动作 ACCEPTED 就是终态，别让 pending 表一直涨
        // （否则每执行一条动作都留一条，越跑越多）
        std::lock_guard<std::mutex> lock(feedback_mutex_);
        pending_by_msg_.erase(msg_id);
        pending_by_task_.erase(p.task_id);
      }
    }
    return;
  }

  if (type != "event") {
    return;
  }
  const std::string kind = data.value("kind", "");
  if (kind != "goal_finished" && kind != "goal_rejected") {
    return;
  }
  const std::string task_id = data.value("task_id", "");
  PendingAction p;
  bool found = false;
  {
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    auto it = pending_by_task_.find(task_id);
    if (it != pending_by_task_.end()) {
      p = it->second;
      found = true;
    }
  }
  if (!found) {
    return;                  // 不是云端本节点发的导航（本地/网页发起）
  }
  const std::string message = data.value("message", "");
  {
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    pending_by_task_.erase(task_id);
    pending_by_msg_.erase(p.msg_id);
  }

  if (kind == "goal_rejected") {
    record_feedback(p, false, "REJECTED", message);
    announce_feedback("导航没能开始，被拒绝了。");
    return;
  }

  const std::string status = data.value("status", "");
  if (status == "SUCCEEDED") {
    record_feedback(p, true, "SUCCEEDED", message);
    announce_feedback(
      p.poi_name.empty() ? "到啦，已经到了。" : "到啦，这里就是" + p.poi_name + "。");
  } else if (status == "CANCELED") {
    // 用户/其它来源取消了：不额外播报，避免和“好的，已取消”重复
    record_feedback(p, false, "CANCELED", message);
  } else {
    record_feedback(p, false, status.empty() ? "ABORTED" : status, message);
    announce_feedback("抱歉，导航没能到达，中途停下了。");
  }
}

// ------------------------------------------------------------------ 咨询 worker

void CloudGatewayNode::consult_worker()
{
  while (running_) {
    std::string question;
    {
      std::unique_lock<std::mutex> lock(wake_mutex_);
      wake_cv_.wait_for(lock, std::chrono::milliseconds(200), [this]() {
          return !running_ || has_pending_;
        });
      if (!has_pending_) {
        continue;
      }
      question.swap(pending_);
      has_pending_ = false;
    }

    // 二次确认 / 取消在本地处理，不再发云端
    bool do_confirm = false;
    bool do_cancel = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const double now = mono_s();
      if (confirm_active_ && now > confirm_deadline_) {
        confirm_active_ = false;
        confirm_actions_.clear();
      }
      if (confirm_active_) {
        if (is_cancel_text(question)) {
          confirm_active_ = false;
          confirm_actions_.clear();
          do_cancel = true;
        } else if (is_confirm_text(question)) {
          do_confirm = true;
        } else {
          // 用户说了别的，丢弃过期确认继续走云端
          confirm_active_ = false;
          confirm_actions_.clear();
        }
      }
    }
    if (do_cancel) {
      const std::string text = "好的，已取消。";
      publish_gateway_state("speaking", text);
      bool played = false;
      try {
        played = audio_->say(text);
      } catch (const std::exception & exc) {
        RCLCPP_WARN(get_logger(), "取消播报失败：%s", exc.what());
      }
      publish_reply(text, "cloud", played);
      continue;
    }
    if (do_confirm) {
      flush_confirmed();
      const std::string text = "好的，开始执行。";
      publish_gateway_state("speaking", text);
      bool played = false;
      try {
        played = audio_->say(text);
      } catch (const std::exception & exc) {
        RCLCPP_WARN(get_logger(), "确认播报失败：%s", exc.what());
      }
      publish_reply(text, "cloud", played);
      continue;
    }

    try {
      publish_gateway_state("thinking", question);
      ChatResult res = ask_cloud(question, question);
      if (!res.ok) {
        RCLCPP_WARN(get_logger(), "云端询问失败：%s", res.error.c_str());
        fallback();
        continue;
      }
      handle_actions(res);
      std::string reply = trim(res.reply);
      std::string speak = trim(res.speak);
      if (reply.empty()) {
        reply = speak;
      }
      if (speak.empty()) {
        speak = reply;
      }
      if (reply.empty()) {
        fallback();
        continue;
      }

      bool played = false;
      publish_gateway_state("speaking", speak);
      if (!res.audio_b64.empty()) {
        try {
          played = audio_->play_base64(res.audio_b64, res.audio_fmt);
        } catch (const std::exception & exc) {
          RCLCPP_WARN(get_logger(), "云端音频播放失败：%s", exc.what());
        }
      } else {
        try {
          played = audio_->say(speak);
        } catch (const std::exception & exc) {
          RCLCPP_WARN(get_logger(), "云端 TTS 播报失败：%s", exc.what());
        }
      }
      publish_reply(reply, "cloud", played, res.end_session);
    } catch (const std::exception & exc) {
      // 任何异常都走兜底：客人至少要听到一句「网络开小差了」
      RCLCPP_WARN(get_logger(), "云端询问失败：%s", exc.what());
      fallback();
    }
  }
}

CloudGatewayNode::ChatResult CloudGatewayNode::ask_cloud(
  const std::string & question, const std::string & /*text*/)
{
  ChatResult res;
  update_map_info();
  std::string session;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    session = session_;
  }

  // 先试 /chat（带 context 和 actions）
  if (params_.chat_enabled) {
    const json body = {
      {"robot_id", params_.robot_id},
      {"session", session},
      {"text", question},
      {"context", build_context(question)},
    };
    const std::string body_path = "/tmp/cloud_chat_body.json";
    if (write_file(body_path, body.dump())) {
      std::string out;
      std::string code;
      const std::string url = join_url(params_.cloud_url, params_.chat_path);
      const int rc = curl_post(url, body_path, params_.timeout_s, out, code);
      if (rc != 0) {
        char msg[128];
        std::snprintf(msg, sizeof(msg), "云端请求失败（curl 退出码 %d）", rc);
        res.error = msg;
        return res;   // 网络失败不再重复请求 /ask，避免双倍超时
      }
      if (code == "200") {
        try {
          json data = json::parse(out);
          if (data.is_object() &&
            (data.contains("actions") || data.contains("reply") ||
            data.contains("speak")))
          {
            res.ok = true;
            res.used_chat = true;
            res.reply = data.value("reply", "");
            res.speak = data.value("speak", "");
            res.audio_b64 = data.value("audio", "");
            res.audio_fmt = data.value("audio_fmt", "wav");
            res.end_session = data.value("end_session", false);
            if (data.contains("actions") && data["actions"].is_array()) {
              res.actions = data["actions"];
            }
            return res;
          }
        } catch (const std::exception &) {
          // 不是合法 /chat 响应，回退到老 /ask
        }
      } else if (code != "404" && code != "405" && code != "501" &&
        !code.empty())
      {
        res.error = "云端 /chat 返回 HTTP " + code + "：" +
          out.substr(0, 120);
        return res;
      }
    }
  }

  // 回退：老的 /ask 纯问答协议
  const json ask_body = {
    {"robot_id", params_.robot_id},
    {"session", session},
    {"text", question},
  };
  const std::string body_path = "/tmp/cloud_ask_body.json";
  if (!write_file(body_path, ask_body.dump())) {
    res.error = "写请求失败";
    return res;
  }
  std::string out;
  std::string code;
  const std::string url = join_url(params_.cloud_url, params_.ask_path);
  const int rc = curl_post(url, body_path, params_.timeout_s, out, code);
  if (rc != 0) {
    char msg[128];
    std::snprintf(msg, sizeof(msg), "云端请求失败（curl 退出码 %d）", rc);
    res.error = msg;
    return res;
  }
  try {
    json data = json::parse(out);
    if (!data.is_object()) {
      res.error = "云端返回不是 JSON 对象";
      return res;
    }
    res.ok = true;
    res.reply = data.value("reply", "");
    res.audio_b64 = data.value("audio", "");
    res.audio_fmt = data.value("audio_fmt", "wav");
    return res;
  } catch (const std::exception &) {
    res.error = "云端返回不是合法 JSON：" + out.substr(0, 120);
    return res;
  }
}

void CloudGatewayNode::fallback()
{
  bool played = false;
  publish_gateway_state("speaking", "网络开小差了");
  try {
    played = audio_->play_offline();
  } catch (const std::exception & exc) {
    RCLCPP_WARN(get_logger(), "兜底播报失败：%s", exc.what());
  }
  publish_reply("网络开小差了，稍后再问一次吧", "offline", played);
}

void CloudGatewayNode::publish_gateway_state(
  const std::string & state, const std::string & text)
{
  if (!state_pub_) {
    return;
  }
  const json payload = {
    {"state", state},
    {"text", text},
    {"ts", std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count()}};
  std_msgs::msg::String msg;
  msg.data = payload.dump();
  state_pub_->publish(msg);
}

void CloudGatewayNode::publish_reply(
  const std::string & text, const std::string & source, bool played,
  bool end_session)
{
  const json payload = {
    {"text", text},
    {"source", source},
    {"audio", played},
    {"end_session", end_session},
    {"ts", std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count()}};

  std_msgs::msg::String msg;
  msg.data = payload.dump();
  reply_pub_->publish(msg);
  RCLCPP_INFO(get_logger(), "reply[%s]: %s", source.c_str(), text.c_str());
}

}  // namespace cerberus_cloud_cpp
