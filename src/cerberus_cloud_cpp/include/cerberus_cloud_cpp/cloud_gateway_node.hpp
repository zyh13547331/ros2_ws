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
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/string.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/battery_state.hpp>

#include "cerberus_cloud_cpp/action_policy.hpp"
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
  struct ChatResult
  {
    bool ok = false;
    std::string reply;
    std::string speak;
    std::string audio_b64;
    std::string audio_fmt = "wav";
    bool end_session = false;
    bool used_chat = false;
    nlohmann::json actions = nlohmann::json::array();
    std::string error;
  };

  // ---- 动作回执：来自 remote_bridge 的 /cerberus/remote/feedback ----
  // 每个 action 发出时记下 msg_id / task_id；ack 与 goal_finished 回来时按它们匹配。
  struct PendingAction
  {
    std::string msg_id;
    std::string task_id;
    std::string command_type;
    std::string poi_name;
    double created_at = 0.0;   // 【SV-7】mono_s() 时间戳，用于 TTL 清理
  };

  struct ActionFeedback
  {
    bool valid = false;
    bool ok = false;
    std::string command_type;
    std::string poi_name;
    std::string status;    // ACCEPTED / SUCCEEDED / ABORTED / FAILED / REJECTED ...
    std::string message;
    double ts = 0.0;
  };

  // say 队列的一项：text + 来源（web=人工播报 / cloud=动回执等）
  struct SayItem
  {
    std::string text;
    std::string source;
  };

  // ---- 输入 ----
  void on_status(const std_msgs::msg::String & msg);
  void on_say(const std_msgs::msg::String & msg);
  void on_mode_state(const std_msgs::msg::String & msg);
  void on_odom(const nav_msgs::msg::Odometry & msg);
  void on_battery(const sensor_msgs::msg::BatteryState & msg);
  void on_diagnostics(const diagnostic_msgs::msg::DiagnosticArray & msg);
  void on_feedback(const std_msgs::msg::String & msg);

  // ---- 定时 ----
  void watchdog();

  // ---- worker ----
  void consult_worker();
  void say_worker();
  ChatResult ask_cloud(const std::string & question, const std::string & text);
  void fallback();
  void publish_reply(
    const std::string & text, const std::string & source, bool played,
    bool end_session = false);
  void publish_gateway_state(const std::string & state, const std::string & text);

  // ---- 工具调用 ----
  nlohmann::json build_context(const std::string & text);
  PolicyContext policy_context();
  bool execute_action(const ActionDecision & decision);
  void handle_actions(ChatResult & result);
  void flush_confirmed();
  void clear_pending_confirm();
  void update_map_info();
  void announce_feedback(const std::string & text);
  void record_feedback(
    const PendingAction & pending, bool ok, const std::string & status,
    const std::string & message);

  static double mono_s();

  CloudParams params_;
  std::unique_ptr<AudioPlayer> audio_;

  // ---- 窗口状态（on_status 与 watchdog 共享）----
  std::mutex state_mutex_;
  bool window_open_ = false;
  double window_deadline_ = 0.0;
  std::string session_;
  double session_last_ = 0.0;
  double confirm_deadline_ = 0.0;
  bool confirm_active_ = false;
  std::vector<ActionDecision> confirm_actions_;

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
  std::condition_variable say_cv_;   // 【SV-8】与 wake_cv_ 分开，各配各的锁
  std::deque<SayItem> say_queue_;
  std::thread say_thread_;

  // ---- 动作回执（on_feedback 与 build_context / execute_action 共享）----
  std::mutex feedback_mutex_;
  std::map<std::string, PendingAction> pending_by_msg_;
  std::map<std::string, PendingAction> pending_by_task_;
  ActionFeedback last_feedback_;

  // ---- 上下文缓存（ROS 回调写入，worker 读取）----
  std::mutex ctx_mutex_;
  std::string mode_;
  bool estop_ = false;
  bool have_pose_ = false;
  double pose_x_ = 0.0;
  double pose_y_ = 0.0;
  std::string last_poi_;
  bool have_battery_ = false;
  double battery_pct_ = 0.0;
  double battery_v_ = 0.0;
  MapInfo map_info_;
  double map_info_at_ = 0.0;

  std::atomic<unsigned long> local_seq_{0};

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr say_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_fallback_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr feedback_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr reply_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

}  // namespace cerberus_cloud_cpp
