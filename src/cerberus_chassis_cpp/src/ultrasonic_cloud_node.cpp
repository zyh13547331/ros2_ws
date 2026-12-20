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
    // 用于把点云时间戳钳制到「TF 已覆盖的最新时刻」，见 publish() 里的长注释。
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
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
    // 高度带：car_v3 前探头 7.3cm、两侧探头 15.6cm，统一用一个 costmap
    // 能接受的固定 z（point_z）而不是测量值 ——
    // 超声波只知道"那个方向有东西"，不知道东西多高。
    point_z_ = declare_parameter<double>("point_z", 0.12);
    // 超过这个距离就不标（超声波 4m 量程太远，把整个房间都画成障碍没意义）
    max_range_ = declare_parameter<double>("max_range", 1.5);
    // 发布周期。默认 10Hz，但要注意：这个点云源进的是
    // controller_server 的 local_costmap（单线程），每帧都要做一次
    // ObservationBuffer::bufferCloud。而超声波只有 3 个探头、
    // arc_points 展开后约 15 个点 ——
    // 用 10Hz 跑 15 个点是纯浪费，把 controller 的控制周期拖慢
    // （实测 /cmd_vel_nav 间隔 p50 从 0.167s 涨到 0.318s）。
    // 调低到 3~5Hz 对避障没影响（超声波本来只补 0.45m 内盲区，
    // 低车速下 3Hz 已够），却能显著减少 costmap 开销。
    const double publish_hz = std::max(
      0.5, declare_parameter<double>("publish_hz", 10.0));
    const auto publish_period = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(1.0 / publish_hz));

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
      publish_period, [this]() {publish();});

    RCLCPP_INFO(
      get_logger(),
      "超声波点云桥接已启动：%s，%.1f Hz，弧 %d 点，最大 %.1f m，失效超时 %.2f s",
      output_topic_.c_str(), publish_hz, arc_points_, max_range_, stale_timeout_);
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
    // 本帧点云的时间戳 = 参与本次计算的最新一路读数的【测量时刻】。
    //
    // 【为什么不能直接用 now()，这是踩过的坑，务必保留】
    // 原来这里写 cloud.header.stamp = now。后果是 local_costmap 整条
    // 导航链路直接死锁，表现是 controller_server 报
    //   [tf_help] Transform data too old when converting from map to odom
    //   No valid trajectories out of 156!  然后机器人一动不动。
    //
    // 机理：ObstacleLayer 给每个 PointCloud2 源都挂了 tf2_ros::MessageFilter，
    // 它在把点云变换到 global_frame 时会用【消息时间戳】查 TF。
    // EKF 的 odom->base_footprint 只有 25Hz，最新一帧 TF 天然滞后约 50ms，
    // 所以任何用 now() 打的戳都【必然领先最新的 TF】，tf2 于是判定
    // “要往未来外推”，走 Buffer::waitForTransform 那条阻塞等待路径。
    // 而 tf2 的 TransformListener 回调内部会持 transfromable_requests 锁后
    // 再去拿 timer 锁，两者与等待方形成 ABA 型锁序反转 —— 一旦撞上，
    // 单线程 executor 里那个线程就永久卡在 pthread_mutex_lock，
    // 该进程的 /tf 订阅再也不被处理，map->odom 从此冻结。
    //
    // 实测证据（2026-xx，cloud_stamp - newest_TF_stamp）：
    //   /semantic_obstacles  med=-0.110  → 比 TF 旧，不等待
    //   /low_obstacles       med=-0.075  → 比 TF 旧，不等待
    //   /ultrasonic_points   med=+0.050  → 71/71 帧全在 TF 未来  ← 元凶
    // 也就是说：加了 cloud_layer 把超声波并进 costmap 之后导航才坏，
    // 根因就是这一个 now()。
    //
    // 改成读数自带的时间戳后，戳比 TF 新一帧（~40ms），MessageFilter
    // 只需在相邻两帧 TF 之间做插值，毫秒级返回，不会进入阻塞路径。
    // 语义上也更正确：点的坐标是用【那个时刻】的测距值算出来的，
    // 用 now 打戳相当于把旧测量冒充成新数据。
    rclcpp::Time stamp = now;
    bool have_stamp = false;
    for (auto & kv : probes_) {
      Probe & p = kv.second;
      if (!p.valid || (now - p.stamp).seconds() > stale_timeout_) {
        continue;
      }
      if (!have_stamp || p.stamp > stamp) {   // 取最新的一路，不让戳倒退
        stamp = p.stamp;
        have_stamp = true;
      }
    }
    if (!have_stamp) {
      // 三路全失效：本帧 pts 为空，发空包只为让 costmap 清掉上一次的标记。
      // 但【时间戳仍然必须钳制】——原来这里写 stamp = now 是个致命 bug：
      // MessageFilter 对空点云【同样会先做 TF 变换再回调】，
      // 用 now() 打戳照样越界、照样触发那个 tf2 锁序反转死锁。
      // 实测证据：改成只钳制非空帧之后，重启约 10 分钟内
      // Transform time 又冻结不动，lag 从 2.5s 涨到 129s，车再次不动。
      stamp = now;
    } else {
      // 有读数时用读数自己的时间戳，语义上更正确（点的坐标是用那一刻
      // 的测距值算出来的，拿 now 打戳等于把旧测量冒充成新数据）。
      // 已在上面的循环里取到最新一路。
    }

    {
      // ---- 关键：把戳钳制到「TF 已覆盖的最新时刻」 ----
      // 注意：这条钳制对【空包和非空包都必须执行】，不能放在 else 里。
      //
      // 为什么必须钳制（踩过的坑，务必保留）：
      // ObstacleLayer 给每个 PointCloud2 源挂的 tf2_ros::MessageFilter
      // 会用【消息时间戳】查 TF。查不到时（时间戳比 buffer 里最新样本还新）
      // 它走 Buffer::waitForTransform —— 内部建一次性 timer + 条件变量阻塞。
      // 而该 timer 的回调只能由 executor 执行，此时 executor 正卡在这个
      // 订阅回调里 → timer 永远不会跑 → 条件变量永远不被唤醒 →
      // 【整个单线程 executor 死锁】。之后该进程的 /tf 订阅再也不被处理，
      // map->odom 冻结，controller_server 报
      //   [tf_help] Transform data too old when converting from map to odom
      //   No valid trajectories out of 156!   车一动不动。
      // 实测 gdb 栈：Thread A 卡在
      //   tf2::BufferCore::addTransformableRequest (waitForTransform 内)
      // Thread B 卡在
      //   tf2::BufferCore::testTransformableRequests (TransformListener 内)
      // 两者互相等锁，永久卡死。
      //
      // 触发阈值（实测 cloud_stamp - newest_TF_stamp）：
      //   /semantic_obstacles  med=-0.11  → 安全（视觉链路本身有 ~110ms 延迟）
      //   /low_obstacles       med=-0.075 → 基本安全
      //   /ultrasonic_points   med=+0.05  → 71/71 帧全在 TF 未来 → 必死
      // 根子在 EKF：odom->base_footprint 只有 25Hz，最新一帧 TF 天然滞后
      // 约 30~50ms；而超声波读数几乎零延迟（lead +0.002s），
      // 于是任何“如实”打戳的超声波点云都必然领先 TF。
      //
      // 所以这里不写死延迟常数，而是每次发布时查一次 TF，取
      // 「最新可用的 odom->base_footprint 时刻」作为上限：
      //   stamp = min(读数时刻, 最新TF时刻 - margin)
      // TF 新鲜时等于不钳制，退化为如实打戳；TF 滞后时自动退到
      // buffer 覆盖范围内。自校准，不依赖手工调参。
      //
      // 【margin 为什么必须是负的，不能只做到 min(...,tf_stamp)】
      // 首次实现是 stamp = min(读数时刻, 最新TF时刻)，实测虽然把
      // 中位数压到 0.0000，但仍有约 1/74 帧溢出到 +0.06s ——
      // 因为 lookupTransform(TimePointZero) 拿到的“最新”时刻，
      // 与 MessageFilter 自己 buffer 里推进的边界并不是同一次比较，
      // 边界上总有窗口期。而这种死锁【只要有一帧越界就会永久卡住】，
      // 概率再低也不行（实测重启后约 12 秒必然触发）。
      // 因此这里主动留出一个完整的 EKF 周期作为余量，
      // 让戳严格落在「TF 已经确定覆盖」的区间内部。
      //
      // 代价：车运动时点云会被认为“晚了一个 EKF 周期”（~150ms）。
      // 0.3m/s 下相当于 4.5cm 位置误差，对 5cm 的栅格可接受；
      // 而一旦越过这条线，整条导航链路会直接死锁，孰轻孰重很清楚。
      // 取值与 semantic_projection 的 stamp_delay(0.15) 对齐，
      // 保证四个 costmap 源的“时间基准”一致，便于排查。
      // 实测 0.05 时仍偶有 1/59 帧溢出到 +0.27s（三路读数同时失效、
      // 走 stamp=now 兜底的那一帧），因此必须留足量。
      const rclcpp::Duration kTfMargin = rclcpp::Duration::from_seconds(0.15);
      try {
        const auto latest = tf_buffer_->lookupTransform(
          odom_frame_, base_frame_, tf2::TimePointZero,
          tf2::durationFromSec(0.02));
        const rclcpp::Time last_covered(latest.header.stamp);
        if (last_covered.nanoseconds() > 0) {
          const rclcpp::Time limit = last_covered - kTfMargin;
          if (stamp > limit) {
            stamp = limit;
          }
        }
      } catch (const std::exception &) {
        // 查不到（EKF 还没起/odom 帧还没发布）：保守退一整个 EKF 周期，
        // 宁可让戳偏旧一点，也不能让它落在 TF 未来。
        stamp = stamp - kTfMargin;
      }
    }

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
    cloud.header.stamp = stamp;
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
  std::string odom_frame_ = "odom";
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