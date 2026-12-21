// remote_bridge：MQTT 命令的业务侧执行器（1:1 移植自 remote_bridge.py）。
//
// 与 monitor_node 的分工：
//   monitor_node  只搬数据（上行 task_status/odom，下行 command -> TaskCommand）
//   remote_bridge 只做业务：解析信封、去重、优先级仲裁，再调
//                 mode_manager / Nav2 / chassis_driver 的真实接口
//
// 线程模型（务必遵守，都是踩过的坑）：
//   * MQTT 回调跑在 mosquitto 网络线程，绝不能在里面阻塞等 future，
//     否则整条链路卡死。回调只入队，ROS 单线程执行器里再消费。
//   * 所有 service/action 调用都用 async + 回调，从不 spin_until_future。
//   * 命令先 ack「已受理」，执行结果走 event。
#pragma once

#include <atomic>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <cerberus_msgs/srv/set_mode.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/follow_waypoints.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "cerberus_monitor_cpp/mqtt_client.hpp"

namespace cerberus_monitor_cpp {

using json = nlohmann::json;

class RemoteBridge : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using FollowWaypoints = nav2_msgs::action::FollowWaypoints;
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  using GoalHandleWps = rclcpp_action::ClientGoalHandle<FollowWaypoints>;

  RemoteBridge();
  ~RemoteBridge() override;

private:
  // ---- 初始化分块（按 Python 版 __init__ 的顺序）----
  void init_params();
  void init_state();
  void init_mqtt();
  void init_ros();
  void init_timers();

  // ---- 下行入口（MQTT 网络线程）----
  void on_mqtt_message(const std::string & payload);
  // ROS 话题形式的本地命令入口（语音节点用）。格式化与 MQTT 完全一致，
  // 直接复用 on_mqtt_message 的解析/幂等/优先级/ACK 全套逻辑，
  // 这样「语音导航」和「网页点下发」走的是同一条路径，急停锁存不会被绕过。
  void on_local_command(const std_msgs::msg::String::ConstSharedPtr msg);
  void remember(const std::string & msg_id);

  // ---- 消费队列（ROS 执行器线程）----
  void drain_queue();
  void dispatch(const json & cmd);
  static bool expired(const json & cmd);

  // ---- 工具 ----
  void ack(const std::string & msg_id, bool ok, const std::string & code,
    const std::string & message, const json & extra = json::object());
  void event(const std::string & kind, const std::string & message,
    const json & fields = json::object());
  static json get_field(const json & payload, const json & cmd,
    const std::string & key, const json & def = json());
  static double get_double(const json & payload, const json & cmd,
    const std::string & key, double def);
  static int get_int(const json & payload, const json & cmd,
    const std::string & key, int def);
  static std::string get_str(const json & payload, const json & cmd,
    const std::string & key, const std::string & def);

  // ---- 命令处理器（等价 Python 的 _cmd_xxx）----
  using Handler = std::function<void(const json & cmd, const json & payload,
      const std::string & msg_id, const std::string & task_id)>;
  void register_handlers();

  void cmd_mode_set(const json &, const json &, const std::string &, const std::string &);
  void cmd_mode_get(const json &, const json &, const std::string &, const std::string &);
  void cmd_follow_start(const json &, const json &, const std::string &, const std::string &);
  void cmd_follow_stop(const json &, const json &, const std::string &, const std::string &);
  void cmd_nav_goto_indoor(const json &, const json &, const std::string &, const std::string &);
  void cmd_nav_goto_poi(const json &, const json &, const std::string &, const std::string &);
  void cmd_nav_waypoints(const json &, const json &, const std::string &, const std::string &);
  void cmd_nav_goto_outdoor(const json &, const json &, const std::string &, const std::string &);
  void cmd_nav_cancel(const json &, const json &, const std::string &, const std::string &);
  void cmd_task_cancel(const json &, const json &, const std::string &, const std::string &);
  void cmd_task_pause(const json &, const json &, const std::string &, const std::string &);
  void cmd_task_resume(const json &, const json &, const std::string &, const std::string &);
  void cmd_task_status(const json &, const json &, const std::string &, const std::string &);
  void cmd_telemetry_get(const json &, const json &, const std::string &, const std::string &);
  void cmd_teleop_enable(const json &, const json &, const std::string &, const std::string &);
  void cmd_teleop_cmd(const json &, const json &, const std::string &, const std::string &);
  void cmd_teleop_disable(const json &, const json &, const std::string &, const std::string &);
  void cmd_safety_estop(const json &, const json &, const std::string &, const std::string &);
  void cmd_safety_clear_estop(const json &, const json &, const std::string &, const std::string &);
  void cmd_safety_clear_fault(const json &, const json &, const std::string &, const std::string &);
  void cmd_media_start(const json &, const json &, const std::string &, const std::string &);
  void cmd_media_stop(const json &, const json &, const std::string &, const std::string &);
  void cmd_media_snapshot(const json &, const json &, const std::string &, const std::string &);
  void cmd_config_set(const json &, const json &, const std::string &, const std::string &);
  void cmd_localization_relocalize(const json &, const json &, const std::string &, const std::string &);
  void cmd_voice_say(const json &, const json &, const std::string &, const std::string &);

  // ---- ROS 回调 ----
  void on_mode_state(const std_msgs::msg::String::ConstSharedPtr & msg);
  void on_nav_cancel(const std_msgs::msg::String::ConstSharedPtr & msg);
  void on_voice_text(const std_msgs::msg::String::ConstSharedPtr & msg);
  void on_voice_intent(const std_msgs::msg::String::ConstSharedPtr & msg);
  void on_voice_status(const std_msgs::msg::String::ConstSharedPtr & msg);
  void on_voice_level(const std_msgs::msg::String::ConstSharedPtr & msg);
  void on_voice_reply(const std_msgs::msg::String::ConstSharedPtr & msg);
  void on_diagnostics(const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr & msg);
  void on_odom(const nav_msgs::msg::Odometry::ConstSharedPtr & msg);
  void on_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr & msg);

  // ---- 模式 / 导航 ----
  bool mode_manager_alive() const;
  bool activate_mode(const std::string & mode);
  void stop_teleop(const std::string & reason);
  void teleop_watchdog();
  bool cancel_active_goal();
  // 调用方没给朝向时，用「车当前位置 -> 目标点」的方位角当目标朝向。
  // 拿不到 map->base_footprint 时返回 std::nullopt（调用方退回 0）。
  std::optional<double> heading_to_goal(double gx, double gy) const;
  void send_nav_goal(const geometry_msgs::msg::PoseStamped & pose,
    const std::string & msg_id, const std::string & task_id, const std::string & summary);
  void send_waypoints_goal(const std::vector<geometry_msgs::msg::PoseStamped> & poses,
    int loops, const std::string & msg_id, const std::string & task_id,
    const std::string & summary);
  bool call_set_bool(
    const rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr & client,
    bool value, const std::string & name);
  bool call_trigger(
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client,
    const std::string & name);

  // ---- 遥测 ----
  json pose_payload() const;
  json sensors_payload();
  json voice_level_payload();
  void publish_telemetry();

  // ---- 配置 ----
  std::string device_id_;
  std::string topic_command_, topic_ack_, topic_event_, topic_telemetry_;
  std::string topic_mode_state_, topic_cancel_, topic_diagnostics_;
  std::string topic_odom_, topic_scan_;
  // 麦克风电平（5Hz）。只进遥测快照，不发 event —— 5Hz 发 MQTT 事件会把
  // 事件缓冲区刷满，面板上的语音记录就全被冲掉了。
  std::mutex level_mutex_;
  nlohmann::json voice_level_ = nullptr;
  double voice_level_at_ = 0.0;
  std::string topic_voice_level_;

  std::string topic_voice_text_, topic_voice_intent_, topic_voice_status_,
    topic_voice_reply_, topic_voice_say_;
  std::string topic_teleop_, topic_initial_pose_;
  std::string indoor_mode_, outdoor_mode_, teleop_mode_;
  bool outdoor_enabled_ = false;
  bool ack_teleop_cmd_ = false;
  double teleop_max_v_ = 0.30, teleop_max_w_ = 0.80;
  double teleop_max_v_cfg_ = 0.30, teleop_max_w_cfg_ = 0.80;
  double teleop_timeout_ = 0.5;
  double telemetry_interval_ = 2.0;
  size_t dedup_size_ = 200;
  size_t queue_size_ = 100;

  // ---- 状态 ----
  std::deque<std::pair<std::string, double>> seen_;   // msg_id -> 受理时刻
  std::mutex queue_mutex_;
  std::deque<json> queue_;
  std::string mode_;
  std::string base_mode_ = "idle";
  bool base_mode_user_set_ = false;
  double mode_state_at_ = 0.0;
  bool estop_ = false, hardware_estop_ = false, teleop_ = false;
  double teleop_last_ = 0.0;
  // NEED_ENABLE 回执限流：前端按住方向键时 cmd 是 10~20Hz，
  // 接管失效后不能每帧都回 ack（见 cmd_teleop_cmd 注释）
  double need_enable_ack_at_ = 0.0;
  bool paused_ = false;
  std::string active_kind_;
  bool have_last_nav_ = false;
  geometry_msgs::msg::PoseStamped last_nav_pose_;
  bool have_last_wps_ = false;
  std::vector<geometry_msgs::msg::PoseStamped> last_wps_poses_;
  int last_wps_loops_ = 0;

  std::unordered_map<std::string, std::string> diag_values_;
  int diag_level_ = 0;
  std::string diag_message_;

  unsigned long long cpu_prev_total_ = 0, cpu_prev_idle_ = 0;
  bool have_cpu_prev_ = false;

  // 位姿 / 雷达
  bool have_odom_ = false;
  nav_msgs::msg::Odometry latest_odom_;
  double scan_min_ = -1.0;
  int scan_points_ = 0;
  double scan_seen_ = 0.0;
  int scan_count_ = 0;
  double scan_window_ = 0.0;
  double scan_hz_ = 0.0;

  // 目标句柄（回调里可能同时改，加锁）
  std::mutex goal_mutex_;
  GoalHandleNav::SharedPtr nav_goal_;
  GoalHandleWps::SharedPtr wps_goal_;

  std::map<std::string, Handler> handlers_;

  // ---- ROS 实体 ----
  std::unique_ptr<MqttClient> mqtt_;
  rclcpp::Client<cerberus_msgs::srv::SetMode>::SharedPtr mode_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr get_mode_client_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr estop_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr clear_fault_client_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp_action::Client<FollowWaypoints>::SharedPtr wps_client_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    initial_pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr voice_say_pub_;
  // /cerberus/remote/feedback：ack/event 的 ROS 副本（JSON），给 cloud_gateway 用
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr feedback_pub_;

  // TF 只用来「发目标点时推断朝向」，不参与控制。
  // 用独立 Buffer + Listener，不共享 nav2 的，避免相互影响。
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::string map_frame_ = "map";
  std::string base_frame_ = "base_footprint";

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_mode_state_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_cancel_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_local_cmd_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr sub_diag_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_voice_text_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_voice_intent_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_voice_status_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_voice_level_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_voice_reply_;

  rclcpp::TimerBase::SharedPtr timer_drain_;
  rclcpp::TimerBase::SharedPtr timer_teleop_;
  rclcpp::TimerBase::SharedPtr timer_telemetry_;
};

}  // namespace cerberus_monitor_cpp
