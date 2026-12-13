// monitor_node：ROS <-> MQTT 搬运桥（1:1 移植自 cerberus_monitor/monitor_node.py）。
//
// 上行（ROS -> MQTT）：
//   task_status -> <prefix>/<device_id>/task_status
//   odom 周期采样 -> <prefix>/<device_id>/position
// 下行（MQTT -> ROS）：
//   <prefix>/<device_id>/command -> task_command
//
// 只做"搬运 + 字段映射"，不含业务判断（那是 remote_bridge 的事）。
// 节点名、话题名、参数名与 Python 版完全一致，可无缝替换。
#include <memory>
#include <string>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "cerberus_monitor_cpp/mqtt_client.hpp"
#include "cerberus_msgs/msg/task_command.hpp"
#include "cerberus_msgs/msg/task_status.hpp"

namespace cerberus_monitor_cpp {

namespace {

// 下行报文里的字段取字符串。
//
// 不能用 json::value("k", std::string{})：键存在但类型不是字符串时它会抛
// type_error.302。网页面板的 payload 就是对象，实测直接把 monitor_node 打死，
// 而它负责全部遥测上行，一死网页就全瞎。这里把非字符串降级成 JSON 文本，
// 下游 remote_bridge 本来就会 parse 字符串形式的 payload。
std::string json_text(const nlohmann::json & j, const char * key)
{
  const auto it = j.find(key);
  if (it == j.end() || it->is_null()) {
    return {};
  }
  return it->is_string() ? it->get<std::string>() : it->dump();
}

}  // namespace


class MonitorNode : public rclcpp::Node
{
public:
  MonitorNode()
  : rclcpp::Node("cerberus_monitor")
  {
    // ---- 参数声明（默认值与 config/monitor_params.yaml 保持一致）----
    declare_parameter("broker_host", "100.103.205.8");
    declare_parameter("broker_port", 1883);
    declare_parameter("keepalive", 60);
    declare_parameter("qos", 1);
    declare_parameter("username", "");
    declare_parameter("password", "");
    declare_parameter("mqtt_tls", false);
    declare_parameter("mqtt_ca_certs", "");
    declare_parameter("mqtt_tls_insecure", false);
    declare_parameter("device_id", "cerberus_01");
    declare_parameter("mqtt_client_id", "");
    declare_parameter("mqtt_topic_prefix", "cerberus");
    declare_parameter("position_interval", 2.0);
    declare_parameter("task_status_topic", "/cerberus/task/status");
    declare_parameter("odom_topic", "odom");
    declare_parameter("task_command_topic", "task_command");

    const std::string broker_host = get_parameter("broker_host").as_string();
    const int broker_port = static_cast<int>(get_parameter("broker_port").as_int());
    const std::string device_id = get_parameter("device_id").as_string();
    // MQTT client id 留空则回退用 device_id；同 broker 上多机必须唯一
    std::string client_id = get_parameter("mqtt_client_id").as_string();
    if (client_id.empty()) {
      client_id = device_id;
    }
    const std::string prefix = get_parameter("mqtt_topic_prefix").as_string();
    const double position_interval = get_parameter("position_interval").as_double();

    topic_status_ = prefix + "/" + device_id + "/task_status";
    topic_position_ = prefix + "/" + device_id + "/position";
    topic_command_ = prefix + "/" + device_id + "/command";

    // ---- MQTT ----
    MqttClient::Options opts;
    opts.host = broker_host;
    opts.port = broker_port;
    opts.client_id = client_id;
    opts.keepalive = static_cast<int>(get_parameter("keepalive").as_int());
    opts.qos = static_cast<int>(get_parameter("qos").as_int());
    opts.username = get_parameter("username").as_string();
    opts.password = get_parameter("password").as_string();
    opts.tls = get_parameter("mqtt_tls").as_bool();
    opts.ca_certs = get_parameter("mqtt_ca_certs").as_string();
    opts.tls_insecure = get_parameter("mqtt_tls_insecure").as_bool();

    mqtt_ = std::make_unique<MqttClient>(opts);
    mqtt_->set_state_callback([this](bool up) {
      if (up) {
        RCLCPP_INFO(get_logger(), "MQTT link up");
      }
    });
    mqtt_->connect();

    // ---- 上行订阅 ----
    sub_status_ = create_subscription<cerberus_msgs::msg::TaskStatus>(
      get_parameter("task_status_topic").as_string(), 10,
      [this](cerberus_msgs::msg::TaskStatus::ConstSharedPtr msg) {
        on_task_status(*msg);
      });

    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      get_parameter("odom_topic").as_string(), 10,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        // 只缓存不立即上报：节奏由 report_position 定时器统一控制
        latest_odom_ = *msg;
        have_odom_ = true;
      });

    // ---- 下行发布 ----
    pub_command_ = create_publisher<cerberus_msgs::msg::TaskCommand>(
      get_parameter("task_command_topic").as_string(), 10);

    mqtt_->subscribe(topic_command_, [this](const std::string & payload) {
      on_command(payload);
    });

    if (position_interval > 0.0) {
      timer_position_ = create_wall_timer(
        std::chrono::duration<double>(position_interval),
        [this]() {report_position();});
    } else {
      RCLCPP_INFO(get_logger(), "position_interval <= 0, position uplink disabled");
    }

    RCLCPP_INFO(
      get_logger(),
      "cerberus_monitor started (C++): broker=%s:%d, client_id=%s, "
      "topics=%s | %s | %s",
      broker_host.c_str(), broker_port, client_id.c_str(),
      topic_status_.c_str(), topic_position_.c_str(), topic_command_.c_str());
  }

  ~MonitorNode() override
  {
    // 先停 MQTT 网络线程，再析构节点，避免回调访问已销毁的 publisher
    if (mqtt_) {
      mqtt_->stop();
    }
  }

private:
  void on_task_status(const cerberus_msgs::msg::TaskStatus & msg)
  {
    // 字段名对齐 TaskStatus.msg：是 state 不是 status，
    // 并附带 header.frame_id 供云端解释 current_pose 的坐标系
    nlohmann::json j{
      {"task_id", msg.task_id},
      {"state", msg.state},
      {"progress", msg.progress},
      {"message", msg.message},
      {"frame_id", msg.header.frame_id},
    };
    mqtt_->publish(topic_status_, j.dump());
    RCLCPP_INFO(
      get_logger(), "Uplink task_status: id=%s state=%s progress=%.2f",
      msg.task_id.c_str(), msg.state.c_str(), msg.progress);
  }

  void report_position()
  {
    if (!have_odom_) {
      RCLCPP_DEBUG(get_logger(), "no odom yet, skip position uplink");
      return;
    }
    const auto & pose = latest_odom_.pose.pose;
    const auto & pos = pose.position;
    const auto & ori = pose.orientation;
    nlohmann::json j{
      {"x", pos.x}, {"y", pos.y}, {"z", pos.z},
      {"qx", ori.x}, {"qy", ori.y}, {"qz", ori.z}, {"qw", ori.w},
    };
    mqtt_->publish(topic_position_, j.dump());
    RCLCPP_INFO(
      get_logger(), "Uplink position: x=%.2f y=%.2f z=%.2f",
      pos.x, pos.y, pos.z);
  }

  void on_command(const std::string & payload)
  {
    nlohmann::json j;
    try {
      j = nlohmann::json::parse(payload);
    } catch (const std::exception &) {
      // 解析失败：非 JSON 报文丢弃并告警（与 Python 版一致）
      RCLCPP_WARN(
        get_logger(), "Downlink ignored, not JSON: %.80s", payload.c_str());
      return;
    }
    if (!j.is_object()) {
      RCLCPP_WARN(
        get_logger(), "Downlink ignored, not a JSON object: %.80s", payload.c_str());
      return;
    }

    cerberus_msgs::msg::TaskCommand cmd;
    cmd.header.stamp = now();
    cmd.task_id = json_text(j, "task_id");
    cmd.command_type = json_text(j, "command_type");
    cmd.target_location = json_text(j, "target_location");
    cmd.order_id = json_text(j, "order_id");
    cmd.payload = json_text(j, "payload");
    pub_command_->publish(cmd);
    RCLCPP_INFO(
      get_logger(), "Downlink task_command: id=%s type=%s",
      cmd.task_id.c_str(), cmd.command_type.c_str());
  }

  std::unique_ptr<MqttClient> mqtt_;
  std::string topic_status_;
  std::string topic_position_;
  std::string topic_command_;

  rclcpp::Subscription<cerberus_msgs::msg::TaskStatus>::SharedPtr sub_status_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Publisher<cerberus_msgs::msg::TaskCommand>::SharedPtr pub_command_;
  rclcpp::TimerBase::SharedPtr timer_position_;

  nav_msgs::msg::Odometry latest_odom_;
  bool have_odom_ = false;
};

}  // namespace cerberus_monitor_cpp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<cerberus_monitor_cpp::MonitorNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
