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
  // 播报音量（dB，作用在 TTS 生成的 wav 上）。voicehat 没有可用 mixer，
  // 只能靠软件增益；默认提 3dB，并用限幅器防止削顶。
  double say_gain_db = 3.0;
  // 是否做 EBU 响度归一化 + 峰值限幅（ffmpeg loudnorm/alimiter 不可用时自动跳过）
  bool tts_loudnorm = true;
  // 归一化目标（LUFS）；-16 适合 1m 内清晰播报
  double tts_target_lufs = -16.0;
  // 峰值上限（dBFS），-1.5 留余量避免削顶
  double tts_peak_db = -1.5;

  // 半双工借麦克风：播报前调 voice 节点的 SetBool 服务让它释放录音设备。
  // 置空 = 不协调。
  std::string release_mic_service = "/cerberus/voice/release_mic";

  // ---- /chat 工具调用（P1）----
  // 优先 POST {cloud_url}/{chat_path}，失败/非 JSON 时回退到老的 {ask_path}。
  std::string chat_path = "/chat";
  std::string ask_path = "/ask";
  bool chat_enabled = true;

  // 本地策略层配置
  std::string maps_dir;                 // 默认 $HOME/ros2_ws/src/cerberus_mapping/maps
  bool confirm_required = true;         // 长距离导航/Poi 前二次确认
  double confirm_distance_m = 3.0;
  double confirm_timeout_s = 20.0;

  // 本地命令出口（remote_bridge 的安全入口）
  std::string local_cmd_topic = "/cerberus/local_command";
  // 上下文话题
  std::string mode_topic = "/cerberus/mode/state";
  std::string odom_topic = "/odometry/filtered";
  std::string odom_fallback_topic = "odom";
  std::string battery_topic = "/battery_state";
  std::string diagnostics_topic = "/diagnostics";
};

CloudParams load_cloud_params(rclcpp::Node & node);

}  // namespace cerberus_cloud_cpp