// 探索状态桥接：把上游 frontier_exploration_ros2 的 marker / completion /
// Nav2 动作状态汇总成 Cerberus 探针和网页沿用的 /cerberus/explore/state JSON。
//
// 真正的探索算法在 frontier_exploration_ros2（上游 m-explore 风格的成熟实现），
// 本节点只做状态翻译，不参与选点、不发导航目标。

#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>

#include <action_msgs/msg/goal_status.hpp>
#include <action_msgs/msg/goal_status_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

class ExploreBridge : public rclcpp::Node
{
public:
  ExploreBridge()
  : Node("explore_bridge")
  {
    state_topic_ = declare_parameter<std::string>("state_topic", "/cerberus/explore/state");
    frontiers_topic_ = declare_parameter<std::string>(
      "frontiers_topic", "/explore/frontiers");
    completion_topic_ = declare_parameter<std::string>(
      "completion_topic", "/exploration_complete");
    nav_status_topic_ = declare_parameter<std::string>(
      "nav_status_topic", "/navigate_to_pose/_action/status");
    publish_period_ = declare_parameter<double>("publish_period", 0.5);

    state_pub_ = create_publisher<std_msgs::msg::String>(state_topic_, 10);

    frontiers_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
      frontiers_topic_, 10,
      [this](visualization_msgs::msg::MarkerArray::ConstSharedPtr msg) {
        std::size_t points = 0;
        for (const auto & marker : msg->markers) {
          if (marker.action == visualization_msgs::msg::Marker::DELETEALL ||
            marker.action == visualization_msgs::msg::Marker::DELETE)
          {
            continue;
          }
          if (marker.type == visualization_msgs::msg::Marker::POINTS) {
            points += marker.points.size();
          } else if (marker.type == visualization_msgs::msg::Marker::SPHERE) {
            points += 1;
          }
        }
        frontier_count_ = points;
        got_frontiers_ = true;
      });

    auto completion_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    completion_qos.reliable();
    completion_qos.transient_local();
    completion_sub_ = create_subscription<std_msgs::msg::Empty>(
      completion_topic_, completion_qos,
      [this](std_msgs::msg::Empty::ConstSharedPtr) {
        if (!completed_) {
          RCLCPP_INFO(
            get_logger(),
            "探索完成（收到 %s），状态切到 finished",
            completion_topic_.c_str());
        }
        completed_ = true;
      });

    nav_status_sub_ = create_subscription<action_msgs::msg::GoalStatusArray>(
      nav_status_topic_, 10,
      [this](action_msgs::msg::GoalStatusArray::ConstSharedPtr msg) {
        bool active = false;
        for (const auto & status : msg->status_list) {
          if (
            status.status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED ||
            status.status == action_msgs::msg::GoalStatus::STATUS_EXECUTING ||
            status.status == action_msgs::msg::GoalStatus::STATUS_CANCELING)
          {
            active = true;
            break;
          }
        }
        nav_active_ = active;
      });

    started_at_ = std::chrono::steady_clock::now();
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(std::max(0.1, publish_period_))),
      [this]() { publishState(); });
    publishState();
  }

private:
  void publishState()
  {
    const char * state = "exploring";
    if (completed_) {
      state = "finished";
    } else if (!got_frontiers_) {
      state = "wait_map";
    } else if (nav_active_) {
      state = "goal_sent";
    }

    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - started_at_).count();
    const std::size_t clusters = completed_ ? 0U : frontier_count_;

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "{\"state\":\"" << state << "\""
        << ",\"clusters\":" << clusters
        << ",\"goal\":" << (nav_active_ ? "true" : "false")
        << ",\"goal_x\":0.0,\"goal_y\":0.0,\"dist\":0.0"
        << ",\"blacklist\":0"
        << ",\"elapsed\":" << elapsed << "}";

    std_msgs::msg::String msg;
    msg.data = oss.str();
    state_pub_->publish(msg);
  }

  std::string state_topic_;
  std::string frontiers_topic_;
  std::string completion_topic_;
  std::string nav_status_topic_;
  double publish_period_{0.5};

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr frontiers_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr completion_sub_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr nav_status_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::chrono::steady_clock::time_point started_at_;
  std::size_t frontier_count_{0};
  bool got_frontiers_{false};
  bool completed_{false};
  bool nav_active_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ExploreBridge>());
  rclcpp::shutdown();
  return 0;
}
