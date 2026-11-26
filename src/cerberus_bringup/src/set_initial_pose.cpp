// 给 amcl 发布一次初始位姿，等价于 RViz 里点 "2D Pose Estimate"。
//
// 为什么需要它：nav2_params.yaml 里 amcl 的 set_initial_pose 是 false，
// 不发初始位姿 amcl 就不会发布 map->odom，整个 map 坐标系都不存在。
// 之所以不敢默认给 (0,0,0)：EKF 的 odom yaw 来自 IMU 绝对航向，每次上电
// 朝向都不一样，默认值很容易是错的，而且错了不会报错——比不定位更危险。
// 所以让调用方显式给值。
//
// 单独运行：
//   ros2 run cerberus_bringup set_initial_pose --ros-args -p pose:="1.20,-0.50,90"
//
// 由 bringup.launch.py 通过 initial_pose:="x,y,yaw" 调用。
//
// 移植要点（1:1 对应原 set_initial_pose.py）：
//   * QoS 必须 TRANSIENT_LOCAL，否则与 amcl 的订阅端不兼容，位姿根本送不到
//   * 必须等 DDS 发现完成（有订阅者）再发，否则连发的几帧全部丢失
//   * 无论如何都要自己退出，不能卡住 launch
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

namespace
{
// 发的次数：amcl 可能还在初始化，只发一次容易丢
constexpr int kPublishTimes = 6;
constexpr double kPublishPeriod = 0.5;
constexpr double kMatchTimeout = 8.0;

using geometry_msgs::msg::PoseWithCovarianceStamped;

class InitialPosePublisher : public rclcpp::Node
{
public:
  InitialPosePublisher()
  : rclcpp::Node("set_initial_pose")
  {
    const std::string raw = declare_parameter<std::string>("pose", "");
    if (raw.empty()) {
      RCLCPP_ERROR(
        get_logger(),
        "参数 pose 为空；用法: -p pose:=\"x,y,yaw度\"，例如 \"0,0,90\"");
      return;
    }

    double x = 0.0, y = 0.0, yaw_deg = 0.0;
    if (!parse_pose(raw, x, y, yaw_deg)) {
      RCLCPP_ERROR(
        get_logger(),
        "参数 pose 格式不对: \"%s\"；应为 \"x,y,yaw度\"，例如 \"0,0,90\"",
        raw.c_str());
      return;
    }

    const double yaw = yaw_deg * M_PI / 180.0;
    PoseWithCovarianceStamped msg;
    msg.header.frame_id = "map";
    msg.pose.pose.position.x = x;
    msg.pose.pose.position.y = y;
    msg.pose.pose.orientation.z = std::sin(yaw / 2.0);
    msg.pose.pose.orientation.w = std::cos(yaw / 2.0);

    // 只给 x/y/yaw 三个方向方差，其余保持 0（表示"未知但不确定度不参与"）。
    // 0.25 -> 标准差 0.5m；0.0687 -> 标准差约 15°
    msg.pose.covariance.fill(0.0);
    msg.pose.covariance[0] = 0.25;
    msg.pose.covariance[7] = 0.25;
    msg.pose.covariance[35] = 0.0687;

    msg_ = msg;
    x_ = x;
    y_ = y;
    yaw_deg_ = yaw_deg;
    left_ = kPublishTimes;
    t0_ = std::chrono::steady_clock::now();

    // durability 必须是 TRANSIENT_LOCAL。amcl 侧订阅要求 TRANSIENT_LOCAL，
    // 而 VOLATILE 发布端 < TRANSIENT_LOCAL 订阅端是不兼容的：
    //   实测启动时刷 "New subscription discovered on '/initialpose',
    //   requesting incompatible QoS ... Last incompatible policy: DURABILITY"，
    //   初始位姿根本没送达，amcl 一直在报 "Please set the initial pose"。
    // 反过来 TRANSIENT_LOCAL 发布端既能匹配 VOLATILE 也能匹配 TRANSIENT_LOCAL。
    rclcpp::QoS qos(rclcpp::KeepLast(1));
    qos.reliable();
    qos.transient_local();
    pub_ = create_publisher<PoseWithCovarianceStamped>("/initialpose", qos);

    timer_ = create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(kPublishPeriod * 1000)),
      [this]() {tick();});

    valid_ = true;
  }

  bool valid() const {return valid_;}
  int left() const {return left_;}

private:
  static bool parse_pose(
    const std::string & raw, double & x, double & y, double & yaw_deg)
  {
    // 去掉所有空白后按逗号切三段
    std::string s;
    for (char c : raw) {
      if (c != ' ' && c != '\t') {
        s.push_back(c);
      }
    }
    std::vector<std::string> parts;
    size_t start = 0;
    while (true) {
      const size_t comma = s.find(',', start);
      if (comma == std::string::npos) {
        parts.push_back(s.substr(start));
        break;
      }
      parts.push_back(s.substr(start, comma - start));
      start = comma + 1;
    }
    if (parts.size() != 3) {
      return false;
    }
    try {
      x = std::stod(parts[0]);
      y = std::stod(parts[1]);
      yaw_deg = std::stod(parts[2]);
    } catch (const std::exception &) {
      return false;
    }
    return true;
  }

  void tick()
  {
    // 关键：必须等 DDS 发现完成、确认 amcl 的订阅真的连上了再发。
    // 实测教训：在节点创建后直接连发 4 条（1.2s 内）会**全部丢失** ——
    // amcl 日志里根本没有 "initialPoseReceived"，位姿完全没生效；
    // 而事后手动 ros2 topic pub 一次就立刻生效。区别只在发现是否已完成。
    if (!started_) {
      const size_t matched = pub_->get_subscription_count();
      if (matched == 0) {
        const double waited = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - t0_).count();
        if (waited < kMatchTimeout) {
          return;
        }
        RCLCPP_WARN(
          get_logger(), "等待 %.0f s 仍没发现 /initialpose 订阅者，仍然尝试发送",
          kMatchTimeout);
      } else {
        RCLCPP_INFO(
          get_logger(), "已连上 %zu 个 /initialpose 订阅者，开始发送", matched);
      }
      started_ = true;
    }

    msg_.header.stamp = now();
    pub_->publish(msg_);
    left_--;
    if (left_ <= 0) {
      RCLCPP_INFO(
        get_logger(), "已发布初始位姿: x=%.3f m, y=%.3f m, yaw=%.1f°",
        x_, y_, yaw_deg_);
      timer_->cancel();
    }
  }

  PoseWithCovarianceStamped msg_;
  double x_ = 0.0, y_ = 0.0, yaw_deg_ = 0.0;
  int left_ = 0;
  bool started_ = false;
  bool valid_ = false;
  std::chrono::steady_clock::time_point t0_;
  rclcpp::Publisher<PoseWithCovarianceStamped>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<InitialPosePublisher>();

  if (node->valid()) {
    // 硬超时 = 等发现 + 发布窗口 + 余量，无论如何都要退出，不能卡住宿主 launch。
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(kMatchTimeout + 8.0);
    while (rclcpp::ok() && node->left() > 0 &&
      std::chrono::steady_clock::now() < deadline)
    {
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (node->left() > 0 && rclcpp::ok()) {
      RCLCPP_WARN(
        node->get_logger(),
        "超时仍未发完（剩 %d 次），强制退出以免拖住 launch", node->left());
    }
  }

  rclcpp::shutdown();
  return 0;
}