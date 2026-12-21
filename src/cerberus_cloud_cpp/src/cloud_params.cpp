// 参数读取。1:1 对应 cloud_gateway_node.py 的 __init__ 前半段。
#include "cerberus_cloud_cpp/cloud_params.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>

namespace cerberus_cloud_cpp
{
namespace
{
std::string trim(const std::string & s)
{
  const auto b = s.find_first_not_of(" \t\r\n");
  if (b == std::string::npos) {
    return {};
  }
  const auto e = s.find_last_not_of(" \t\r\n");
  return s.substr(b, e - b + 1);
}

std::string lower(std::string s)
{
  std::transform(
    s.begin(), s.end(), s.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return s;
}
}  // namespace

CloudParams load_cloud_params(rclcpp::Node & n)
{
  CloudParams p;

  // rstrip('/')：调用方常在地址末尾带斜杠，拼 /ask 时会变成 //ask
  std::string url = n.declare_parameter<std::string>(
    "cloud_url", "http://100.120.141.51:8300");
  while (!url.empty() && url.back() == '/') {
    url.pop_back();
  }
  p.cloud_url = url;

  p.timeout_s = n.declare_parameter<double>("timeout_s", 6.0);
  p.robot_id = n.declare_parameter<std::string>("robot_id", "cerberus_01");
  p.session_ttl = n.declare_parameter<double>("session_ttl", 120.0);

  p.playback_device = n.declare_parameter<std::string>(
    "playback_device", "plughw:0,0");
  p.offline_wav = n.declare_parameter<std::string>(
    "offline_wav", "media/offline.wav");
  p.enabled = n.declare_parameter<bool>("enabled", true);

  p.say_topic = trim(
    n.declare_parameter<std::string>(
      "say_topic", "/cerberus/voice/say"));
  p.tts_engine = lower(trim(
      n.declare_parameter<std::string>("tts_engine", "edge-tts")));
  p.tts_voice = trim(
    n.declare_parameter<std::string>(
      "tts_voice", "zh-CN-XiaoxiaoNeural"));
  p.tts_timeout = n.declare_parameter<double>("tts_timeout", 15.0);
  p.say_gain_db = n.declare_parameter<double>("say_gain_db", 3.0);
  p.tts_loudnorm = n.declare_parameter<bool>("tts_loudnorm", true);
  p.tts_target_lufs = n.declare_parameter<double>("tts_target_lufs", -16.0);
  p.tts_peak_db = n.declare_parameter<double>("tts_peak_db", -1.5);

  p.release_mic_service = trim(
    n.declare_parameter<std::string>(
      "release_mic_service", "/cerberus/voice/release_mic"));

  // ---- /chat 工具调用 ----
  p.chat_path = trim(n.declare_parameter<std::string>("chat_path", "/chat"));
  p.ask_path = trim(n.declare_parameter<std::string>("ask_path", "/ask"));
  p.chat_enabled = n.declare_parameter<bool>("chat_enabled", true);

  const char * home = std::getenv("HOME");
  const std::string default_maps = std::string(home ? home : "/root") +
    "/ros2_ws/src/cerberus_mapping/maps";
  p.maps_dir = trim(n.declare_parameter<std::string>("maps_dir", default_maps));
  p.confirm_required = n.declare_parameter<bool>("confirm_required", true);
  p.confirm_distance_m = n.declare_parameter<double>("confirm_distance_m", 3.0);
  p.confirm_timeout_s = n.declare_parameter<double>("confirm_timeout_s", 20.0);

  p.local_cmd_topic = trim(n.declare_parameter<std::string>(
      "local_cmd_topic", "/cerberus/local_command"));
  p.mode_topic = trim(n.declare_parameter<std::string>(
      "mode_topic", "/cerberus/mode/state"));
  p.odom_topic = trim(n.declare_parameter<std::string>(
      "odom_topic", "/odometry/filtered"));
  p.odom_fallback_topic = trim(n.declare_parameter<std::string>(
      "odom_fallback_topic", "odom"));
  p.battery_topic = trim(n.declare_parameter<std::string>(
      "battery_topic", "/battery_state"));
  p.diagnostics_topic = trim(n.declare_parameter<std::string>(
      "diagnostics_topic", "/diagnostics"));

  return p;
}

}  // namespace cerberus_cloud_cpp