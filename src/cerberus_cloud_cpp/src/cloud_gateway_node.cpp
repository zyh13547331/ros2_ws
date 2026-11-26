// 云端咨询网关本体。1:1 移植自 cloud_gateway_node.py。
#include "cerberus_cloud_cpp/cloud_gateway_node.hpp"

#include <chrono>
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

  if (!params_.say_topic.empty()) {
    say_sub_ = create_subscription<std_msgs::msg::String>(
      params_.say_topic, 10,
      [this](const std_msgs::msg::String & msg) {on_say(msg);});
  }

  watchdog_timer_ = create_wall_timer(
    std::chrono::seconds(1), [this]() {watchdog();});

  consult_thread_ = std::thread([this]() {consult_worker();});
  if (!params_.say_topic.empty()) {
    say_thread_ = std::thread([this]() {say_worker();});
  }

  RCLCPP_INFO(
    get_logger(),
    "cloud gateway started: api=%s timeout=%.1fs offline_wav=%s",
    params_.cloud_url.empty() ? "(未配置)" : params_.cloud_url.c_str(),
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
    say_queue_.push_back(std::string());
  }
  wake_cv_.notify_all();
  if (say_thread_.joinable()) {
    say_thread_.join();
  }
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
  std::string text = data.value("text", "");
  // 去首尾空白，空文本没有意义
  const auto b = text.find_first_not_of(" \t\r\n");
  text = (b == std::string::npos) ? std::string() :
    text.substr(b, text.find_last_not_of(" \t\r\n") - b + 1);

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
    window_open_ = false;
  } else if (state == "consult" && !text.empty()) {
    bool open = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      open = window_open_;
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
}

void CloudGatewayNode::watchdog()
{
  // 节点侧超时发 idle 之前，这里先按 deadline 兜底关窗（节点挂了也不悬着）
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (window_open_ && mono_s() > window_deadline_) {
    window_open_ = false;
  }
}

// ------------------------------------------------------------------ 网页人工播报

void CloudGatewayNode::on_say(const std_msgs::msg::String & msg)
{
  std::string text = msg.data;
  const auto b = text.find_first_not_of(" \t\r\n");
  if (b == std::string::npos) {
    return;
  }
  text = text.substr(b, text.find_last_not_of(" \t\r\n") - b + 1);

  std::lock_guard<std::mutex> lock(say_mutex_);
  // 连续点发送会把队列堆满，老的播报已经没意义了，丢掉最旧的
  while (say_queue_.size() > 4) {
    say_queue_.pop_front();
  }
  say_queue_.push_back(text);
  wake_cv_.notify_all();
}

void CloudGatewayNode::say_worker()
{
  while (running_) {
    std::string text;
    {
      std::unique_lock<std::mutex> lock(say_mutex_);
      // 用一个短超时轮询，避免 running_ 变化时还要额外维护条件变量
      // （两步等待，语义简单且不会漏唤醒）
      wake_cv_.wait_for(lock, std::chrono::milliseconds(200), [this]() {
          return !running_ || !say_queue_.empty();
        });
      if (!say_queue_.empty()) {
        text = say_queue_.front();
        say_queue_.pop_front();
      }
    }
    if (text.empty()) {
      if (!running_) {
        break;
      }
      continue;
    }

    bool played = false;
    try {
      played = audio_->say(text);
    } catch (const std::exception & exc) {
      RCLCPP_WARN(get_logger(), "网页播报失败：%s", exc.what());
    }
    // 合成失败也要让网页看到，否则操作员以为按了没反应
    publish_reply(text, played ? "web" : "web-tts-failed", played);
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
    try {
      ask_cloud(question);
    } catch (const std::exception & exc) {
      // 任何异常都走兜底：客人至少要听到一句「网络开小差了」
      RCLCPP_WARN(get_logger(), "云端询问失败：%s", exc.what());
      fallback();
    }
  }
}

void CloudGatewayNode::ask_cloud(const std::string & question)
{
  std::string session;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    session = session_;
  }
  const std::string body = json{
    {"robot_id", params_.robot_id},
    {"session", session},
    {"text", question}}.dump();

  // 请求体走临时文件：用双管道同时喂 stdin + 读 stdout 容易在
  // 「云端不读完就返回」时死锁，落盘最简单也最容易排查（失败时能直接看）。
  const std::string body_path = "/tmp/cloud_ask_body.json";
  {
    std::ofstream f(body_path, std::ios::binary);
    if (!f) {
      throw std::runtime_error("写请求体失败");
    }
    f << body;
  }

  // 用 curl 而不是引 HTTP 客户端库：这台机器上 curl 一定有，超时语义
  // 清楚（--max-time），失败原因也直接可读。
  char cmd[1024];
  std::snprintf(
    cmd, sizeof(cmd),
    "curl -sS --max-time %.1f -X POST -H 'Content-Type: application/json' "
    "--data-binary @%s '%s/ask'",
    params_.timeout_s, body_path.c_str(), params_.cloud_url.c_str());

  std::string out;
  FILE * pipe = popen(cmd, "r");
  if (pipe == nullptr) {
    throw std::runtime_error("popen 失败");
  }
  char buf[1024];
  size_t n = 0;
  while ((n = std::fread(buf, 1, sizeof(buf), pipe)) > 0) {
    out.append(buf, n);
  }
  const int rc = pclose(pipe);
  if (rc != 0) {
    char msg[128];
    std::snprintf(msg, sizeof(msg), "云端请求失败（curl 退出码 %d）", rc);
    throw std::runtime_error(msg);
  }

  json data;
  try {
    data = json::parse(out);
  } catch (const std::exception &) {
    throw std::runtime_error(
            "云端返回不是合法 JSON：" + out.substr(0, 120));
  }
  if (!data.is_object()) {
    throw std::runtime_error("云端返回不是 JSON 对象");
  }

  std::string reply = data.value("reply", "");
  const auto b = reply.find_first_not_of(" \t\r\n");
  reply = (b == std::string::npos) ? std::string() :
    reply.substr(b, reply.find_last_not_of(" \t\r\n") - b + 1);
  if (reply.empty()) {
    fallback();
    return;
  }

  bool played = false;
  const std::string audio_b64 = data.value("audio", "");
  if (!audio_b64.empty()) {
    // 与网页人工播报共用同一把播放锁（在 AudioPlayer 里），
    // 两条线程同时开 ALSA 放音流会互相抢 I2S 时钟。
    try {
      played = audio_->play_base64(
        audio_b64, data.value("audio_fmt", "wav"));
    } catch (const std::exception & exc) {
      RCLCPP_WARN(get_logger(), "云端音频播放失败：%s", exc.what());
    }
  }
  publish_reply(reply, "cloud", played);
}

void CloudGatewayNode::fallback()
{
  bool played = false;
  try {
    played = audio_->play_offline();
  } catch (const std::exception & exc) {
    RCLCPP_WARN(get_logger(), "兜底播报失败：%s", exc.what());
  }
  publish_reply("网络开小差了，稍后再问一次吧", "offline", played);
}

void CloudGatewayNode::publish_reply(
  const std::string & text, const std::string & source, bool played)
{
  const json payload = {
    {"text", text},
    {"source", source},
    {"audio", played},
    {"ts", std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count()}};

  std_msgs::msg::String msg;
  msg.data = payload.dump();
  reply_pub_->publish(msg);
  RCLCPP_INFO(get_logger(), "reply[%s]: %s", source.c_str(), text.c_str());
}

}  // namespace cerberus_cloud_cpp