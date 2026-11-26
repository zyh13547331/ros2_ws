// 云端网关参数。
//
// 全部集中在结构体：节点本体只做「收状态 -> 排队 -> 问云端 -> 播报 -> 发回复」，
// 想换云端地址/播报设备只改 yaml。
#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>

namespace cerberus_cloud_cpp
{
struct CloudParams
{
  // 云端商品 API 基址。留空 = 完全禁用咨询（只保留网页播报）。
  std::string cloud_url = "http://100.120.141.51:8300";
  double timeout_s = 6.0;
  std::string robot_id = "cerberus_01";
  // 一次唤醒 = 一个会话；超过 session_ttl 没说话，下次唤醒换新 session
  double session_ttl = 120.0;

  std::string playback_device = "plughw:0,0";
  std::string offline_wav = "media/offline.wav";
  bool enabled = true;

  // 网页人工播报：面板输入文字 -> /cerberus/voice/say -> 本地 TTS 播报。
  // voice: edge-tts（需联网，音质好）；espeak: 纯离线，机器味重但断网可用。
  // 置空 = 关闭网页播报。
  std::string say_topic = "/cerberus/voice/say";
  std::string tts_engine = "edge-tts";
  std::string tts_voice = "zh-CN-XiaoxiaoNeural";
  double tts_timeout = 15.0;
  // 播报音量（dB，作用在 TTS 生成的 wav 上）。voicehat 没有 mixer，
  // 只能靠软件增益。
  double say_gain_db = 0.0;

  // 半双工借麦克风：播报前调 voice 节点的 SetBool 服务让它释放录音设备。
  // 置空 = 不协调。
  std::string release_mic_service = "/cerberus/voice/release_mic";
};

CloudParams load_cloud_params(rclcpp::Node & node);

}  // namespace cerberus_cloud_cpp