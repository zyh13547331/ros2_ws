// 参数读取。1:1 对应 cloud_gateway_node.py 的 __init__ 前半段。
#include "cerberus_cloud_cpp/cloud_params.hpp"

#include <algorithm>
#include <cctype>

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
  p.say_gain_db = n.declare_parameter<double>("say_gain_db", 0.0);

  p.release_mic_service = trim(
    n.declare_parameter<std::string>(
      "release_mic_service", "/cerberus/voice/release_mic"));

  return p;
}

}  // namespace cerberus_cloud_cpp