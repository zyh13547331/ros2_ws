// 云端咨询网关：唤醒窗口内的非指令文本 -> 云端商品 API -> 回复文本+语音。
//
// 职责边界（和语音节点一样刻意收窄）：
//   * 只做转发与兜底，不存商品、不检索、不算——那些全在云端。
//   * 切模式/急停等安全链路与本节点无关，本节点挂掉车照常工作。
//   * 断网/超时 -> 播本地 offline.wav，回复话题发兜底文案。
//
// 链路：
//   /cerberus/voice/status  {"state":"awake|cmd|idle|consult","text":..}
//       awake  -> 开咨询窗口（记 deadline），起新 session
//       cmd/idle -> 关窗
//       consult -> 窗口内才处理：POST {cloud_url}/ask
//   /cerberus/voice/reply   {"text":..,"source":"cloud|offline","audio":bool}
//
// 线程模型：HTTP（最长 timeout_s）和 aplay 都放 worker 线程——executor
// 回调里阻塞会把 status 消费卡住，窗口状态就乱了。窗口内连续多句
// 只处理最新一句（pending 槽位覆盖），旧问题客人自己会再问。
#pragma once

#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/string.hpp>

#include "cerberus_cloud_cpp/audio_player.hpp"
#include "cerberus_cloud_cpp/cloud_params.hpp"

namespace cerberus_cloud_cpp
{
class CloudGatewayNode : public rclcpp::Node
{
public:
  explicit CloudGatewayNode(const rclcpp::NodeOptions & options);
  ~CloudGatewayNode() override;

private:
  // ---- 输入 ----
  void on_status(const std_msgs::msg::String & msg);
  void on_say(const std_msgs::msg::String & msg);

  // ---- 定时 ----
  void watchdog();

  // ---- worker ----
  void consult_worker();
  void say_worker();
  void ask_cloud(const std::string & question);
  void fallback();
  void publish_reply(
    const std::string & text, const std::string & source, bool played);

  static double mono_s();

  CloudParams params_;
  std::unique_ptr<AudioPlayer> audio_;

  // ---- 窗口状态（on_status 与 watchdog 共享）----
  std::mutex state_mutex_;
  bool window_open_ = false;
  double window_deadline_ = 0.0;
  std::string session_;
  double session_last_ = 0.0;

  // ---- 咨询 worker ----
  // 槽位覆盖语义：只保留最新一句待处理问题，旧的直接丢弃
  std::mutex wake_mutex_;
  std::condition_variable wake_cv_;
  std::string pending_;
  bool has_pending_ = false;
  std::atomic<bool> running_{true};
  std::thread consult_thread_;

  // ---- 网页播报 worker ----
  std::mutex say_mutex_;
  std::deque<std::string> say_queue_;
  std::thread say_thread_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr say_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr reply_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

}  // namespace cerberus_cloud_cpp