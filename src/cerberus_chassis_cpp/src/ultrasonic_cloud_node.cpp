// 超声波 -> PointCloud2 桥接节点。
//
// 为什么需要它：Nav2 的 ObstacleLayer 不直接吃 sensor_msgs/Range，
// 而 local_costmap 已经有 「scan + semantic + low_obs」 三个 PointCloud2
// 源在正常工作（实测 127/127 点进代价地图）。把超声波也转成点云，
// 就能复用这条已经验证过的通路，不用另开 RangeSensorLayer
// 那套扇形模型参数（no_readings_timeout / clear_on_max_reading 等）。
//
// 关键设计：**扇形展开成一小段弧，不是单点**。
// 实测三个探头 FOV 只有 0.26 rad（15°），装在同一位置只朝不同方向。
// 若每个探头只发 1 个点，costmap 上就是 3 个孤立格子，
// 中间全是空的 —— 车会从点与点之间"擦过去"。
// 按 FOV 展开成 5 个点（覆盖 ±7.5°），才形成一段连续障碍。
//
// 无回波时底盘根本不会发布该话题（publishers.hpp 里 US_INVALID 直接 return），
// 所以这里不需要处理"假数据"，只需在超时后停止发布即可。

#include <cmath>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace
{

struct Probe
{
  std::string name;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr sub;
  double range = 0.0;
  bool valid = false;
  rclcpp::Time stamp;
};

}  // namespace

class UltrasonicCloudNode : public rclcpp::Node
{
public:
  UltrasonicCloudNode()
  : rclcpp::Node("ultrasonic_cloud")
  {
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    output_topic_ = declare_parameter<std::string>(
      "output_topic", "/ultrasonic_points");
    // 沿 FOV 展开成多少个点。3 够用，5 更连续（实测 3 个不足以连成一段）
    arc_points_ = std::max(1, static_cast<int>(
      declare_parameter<int64_t>("arc_points", 5)));
    // 单帧最多发多少点（3 探头 x arc_points 的兜底上限）
    max_points_ = std::max(1, static_cast<int>(
      declare_parameter<int64_t>("max_points", 64)));
    // 读数超过这么久没更新就当失效，不再把它画进地图。
    // 底盘 10Hz 发布，0.5s 足够宽松又能挡住"停车后残留旧值"。
    stale_timeout_ = declare_parameter<double>("stale_timeout", 0.5);
    // 高度带：超声波装在 8.5cm，但 car 有起伏，取一个小范围把它抬到
    // costmap 能接受的高度。z 用固定值而不是测量值 ——
    // 超声波只知道"那个方向有东西"，不知道东西多高。
    point_z_ = declare_parameter<double>("point_z", 0.12);
    // 超过这个距离就不标（超声波 4m 量程太远，把整个房间都画成障碍没意义）
    max_range_ = declare_parameter<double>("max_range", 1.5);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    for (const auto & name : {"left", "center", "right"}) {
      Probe p;
      p.name = name;
      p.sub = create_subscription<sensor_msgs::msg::Range>(
        std::string("ultrasonic/") + name, 10,
        [this, name](sensor_msgs::msg::Range::SharedPtr m) {on_range(name, m);});
      probes_[name] = p;
    }

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, 10);
    timer_ = create_wall_timer(
      std::chrono::milliseconds(100), [this]() {publish();});

    RCLCPP_INFO(
      get_logger(),
      "超声波点云桥接已启动：%s，弧 %d 点，最大 %.1f m，失效超时 %.2f s",
      output_topic_.c_str(), arc_points_, max_range_, stale_timeout_);
  }

private:
  void on_range(const std::string & name,
    const sensor_msgs::msg::Range::SharedPtr & msg)
  {
    auto it = probes_.find(name);
    if (it == probes_.end()) {
      return;
    }
    // 量程外/无效值直接丢弃：底盘对无效读数是不发（US_INVALID 早退），
    // 但 0 或负数仍可能出现，挡一下避免把车自己标成障碍。
    if (!(msg->range > msg->min_range && msg->range <= msg->max_range)) {
      it->second.valid = false;
      return;
    }
    it->second.range = msg->range;
    it->second.valid = true;
    it->second.stamp = msg->header.stamp;
  }

  void publish()
  {
    const rclcpp::Time now = get_clock()->now();
    std::vector<tf2::Vector3> pts;

    for (auto & kv : probes_) {
      Probe & p = kv.second;
      if (!p.valid) {
        continue;
      }
      // 读数过期就不再画：车停下后底盘可能不再发布，
      // 残留的旧读数会让 costmap 上一直挂着幽灵障碍。
      if ((now - p.stamp).seconds() > stale_timeout_) {
        continue;
      }
      if (p.range > max_range_) {
        continue;
      }

      // 取探头在 base_frame 下的位姿。取不到就跳过这一路，
      // 绝不拿默认朝向凑数 —— 那样会把障碍画到错误方向。
      tf2::Transform pose;
      const std::string link = "ultrasonic_" + p.name + "_link";
      try {
        const auto tf = tf_buffer_->lookupTransform(
          base_frame_, link, tf2::TimePointZero,
          tf2::durationFromSec(0.05));
        pose.setOrigin(tf2::Vector3(
            tf.transform.translation.x, tf.transform.translation.y,
            tf.transform.translation.z));
        pose.setRotation(tf2::Quaternion(
            tf.transform.rotation.x, tf.transform.rotation.y,
            tf.transform.rotation.z, tf.transform.rotation.w));
      } catch (const std::exception &) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "拿不到 %s -> %s 的 TF，跳过该探头", link.c_str(), base_frame_.c_str());
        continue;
      }

      // 沿 FOV 均匀展开成一串点。
      // 超声波测的是"这一小段锥内最近回波"，我们不知道它在锥内的确切角度，
      // 所以把它画成整段弧 —— 宁可稍微保守（多标一点），
      // 也不要漏掉真正挡路的那个点。
      const float fov = 0.26f;   // 与底盘 field_of_view 一致
      const float half = fov * 0.5f;
      const int n = arc_points_;
      for (int i = 0; i < n; ++i) {
        const float t = (n == 1) ? 0.0f :
          (static_cast<float>(i) / static_cast<float>(n - 1) * 2.0f - 1.0f);
        const float yaw = t * half;
        // 探头坐标系：x 朝前（探头朝向），所以点在 (r*cos, r*sin, 0)
        const tf2::Vector3 local(
          static_cast<float>(p.range) * std::cos(yaw),
          static_cast<float>(p.range) * std::sin(yaw),
          0.0f);
        tf2::Vector3 world = pose * local;
        // 高度统一抬到 point_z_：超声波不测高度，用固定值让 costmap 接受
        world.setZ(static_cast<float>(point_z_));
        pts.push_back(world);
        if (static_cast<int>(pts.size()) >= max_points_) {
          break;
        }
      }
      if (static_cast<int>(pts.size()) >= max_points_) {
        break;
      }
    }

    // 空也要发：costmap 靠空包清掉上一次的标记。
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = now;
    cloud.header.frame_id = base_frame_;
    sensor_msgs::PointCloud2Modifier mod(cloud);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(pts.size());
    if (!pts.empty()) {
      sensor_msgs::PointCloud2Iterator<float> ix(cloud, "x");
      sensor_msgs::PointCloud2Iterator<float> iy(cloud, "y");
      sensor_msgs::PointCloud2Iterator<float> iz(cloud, "z");
      for (const auto & p : pts) {
        *ix = static_cast<float>(p.x());
        *iy = static_cast<float>(p.y());
        *iz = static_cast<float>(p.z());
        ++ix; ++iy; ++iz;
      }
    }
    pub_->publish(cloud);
  }

  std::string base_frame_ = "base_footprint";
  std::string output_topic_ = "/ultrasonic_points";
  int arc_points_ = 5;
  int max_points_ = 64;
  double stale_timeout_ = 0.5;
  double point_z_ = 0.12;
  double max_range_ = 1.5;

  std::unordered_map<std::string, Probe> probes_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<UltrasonicCloudNode>());
  rclcpp::shutdown();
  return 0;
}