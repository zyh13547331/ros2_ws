// 音频播放：TTS 合成、格式归一化、aplay 播放、半双工借麦克风。
//
// 单独成文件的理由：这是整个网关里最容易出环境问题的一块（ffmpeg 缺、
// ALSA 设备被占、edge-tts 断网），而且每个失败点都有独立的诊断信息。
// 把「怎么播」和「播什么」分开，网关本体只剩业务判断。
//
// 与 Python 版的一处关键差异：play_lock 用 std::mutex 保证同一时刻只有
// 一条播放流。实测两条 aplay 同时开会互抢 I2S 时钟，后开的那条
// hw_params 直接失败或两条都被截断。
#pragma once

#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <std_srvs/srv/set_bool.hpp>

#include "cerberus_cloud_cpp/cloud_params.hpp"

namespace cerberus_cloud_cpp
{
class AudioPlayer
{
public:
  AudioPlayer(rclcpp::Node * node, const CloudParams & params);

  // 把文本合成成 16k/mono wav，返回路径；失败返回空串。
  // 依次尝试 edge-tts（联网、音质好）与 espeak-ng（离线兜底）。
  std::string tts_wav(const std::string & text);

  // 播放 wav 文件。返回 true 表示 aplay 成功。
  bool play_wav(const std::string & path);

  // 播放任意格式（wav 直通，mp3 先 ffmpeg 转 16k 单声道）。
  bool play_any(const std::string & path, bool is_wav);

  // 播 base64 编码的音频（云端返回），返回是否播放成功。
  bool play_base64(const std::string & b64, const std::string & fmt);

    // 一串「合成 + 借麦 + 播放 + 还麦」的完整播报，串行化。
    // 返回是否真的播出来了。
    bool say(const std::string & text);

  // 播本地兜底语音（断网时用）。
    bool play_offline();

    // 云端回复的完整播报路径（播放 + 借麦 + 还麦）。
    bool play_payload(const std::string & path, bool is_wav);

private:
  // 半双工：播报前请语音节点让出麦克风。返回 true=拿到了（可以播）。
  //
  // 全双工（voice 节点 half_duplex=false）或服务不在时直接放行——
  // 此时 aplay 会和录音抢 I2S 时钟，但那是配置问题，不该让播报完全不可用。
  bool acquire_mic();
  void release_mic();
  bool call_release(bool hold);

  std::string tts_edge(const std::string & text, const std::string & out_path);
  std::string tts_espeak(const std::string & text);

  rclcpp::Node * node_;
  const CloudParams & params_;
  rclcpp::Logger logger_;

  // 播报串行化：consult 回复和网页人工播报是两条独立线程，
  // 同时 aplay 会互相抢占 I2S 时钟。
  std::mutex play_mutex_;

  std::string offline_path_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr release_client_;
};

}  // namespace cerberus_cloud_cpp