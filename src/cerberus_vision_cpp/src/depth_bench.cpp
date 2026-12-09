// 低处障碍避障方案的性能基准（C++，板上实测用）。
//
// 目的：回答「用深度相机补雷达盲区，到底要多少 CPU」这个问题。
// 两种候选方案都在这里实现并测量，用真实深度图跑，不靠估算：
//
//   方案 A —— 高度裁剪点云（喂 nav2 的 ObstacleLayer/PointCloud2 源）
//     深度图 -> 逐像素反投影 -> 变换到 base_footprint -> 只留高度带内的点
//     -> 发布 PointCloud2。代价地图把它当成一个普通观测源。
//
//   方案 B —— 2.5D 栅格（自己维护高度图，类似 octomap 的轻量替代）
//     同样反投影，但直接投影进一个 0.05m 的二维栅格，每格记录
//     「高度带内是否有回波」。输出是一张小的占据栅格，不用代价地图
//     的射线追踪，也不用 tf2 MessageFilter。
//
// 两者都在同一帧深度图上跑，输出同一套统计，可以直接比。
//
// 用法（板上）：
//   ros2 run cerberus_vision_cpp depth_bench_node --ros-args \
//     -p stride:=2 -p frames:=120 -p height_min:=0.02 -p height_max:=0.20
//
// 输出：每帧耗时（ms）的 min/avg/p95、点数、栅格格子数、等效 CPU 占用。
// 一个 640x480@30Hz 的相机，若单帧耗时 t 毫秒，则每秒开销 = t*30/1000 秒。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <numeric>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace
{

using Clock = std::chrono::steady_clock;

double ms_since(const Clock::time_point & t0)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

// 分位数（线性插值），用于 p95 —— 平均值会被偶发尖峰带偏，p95 更能反映
// 「最慢的那几帧会不会拖垮 control loop」。
double percentile(std::vector<double> v, double q)
{
  if (v.empty()) {
    return 0.0;
  }
  std::sort(v.begin(), v.end());
  const double pos = q * static_cast<double>(v.size() - 1);
  const size_t lo = static_cast<size_t>(std::floor(pos));
  const size_t hi = std::min(lo + 1, v.size() - 1);
  const double frac = pos - static_cast<double>(lo);
  return v[lo] * (1.0 - frac) + v[hi] * frac;
}

struct Stats
{
  std::vector<double> samples;
  void add(double v) {samples.push_back(v);}
  double min() const
  {
    return samples.empty() ? 0.0 :
           *std::min_element(samples.begin(), samples.end());
  }
  double max() const
  {
    return samples.empty() ? 0.0 :
           *std::max_element(samples.begin(), samples.end());
  }
  double avg() const
  {
    if (samples.empty()) {return 0.0;}
    return std::accumulate(samples.begin(), samples.end(), 0.0) /
           static_cast<double>(samples.size());
  }
  double p95() const {return percentile(samples, 0.95);}
};

}  // namespace

class DepthBenchNode : public rclcpp::Node
{
public:
  DepthBenchNode()
  : rclcpp::Node("depth_bench")
  {
    stride_ = std::max(1, static_cast<int>(declare_parameter<int>("stride", 2)));
    frames_ = std::max(1, static_cast<int>(declare_parameter<int>("frames", 100)));
    height_min_ = declare_parameter<double>("height_min", 0.02);
    height_max_ = declare_parameter<double>("height_max", 0.20);
    min_range_ = declare_parameter<double>("min_range", 0.15);
    max_range_ = declare_parameter<double>("max_range", 4.0);
    target_frame_ = declare_parameter<std::string>("target_frame", "base_footprint");
    grid_res_ = declare_parameter<double>("grid_res", 0.05);
    grid_half_ = declare_parameter<double>("grid_half_m", 1.5);
    depth_topic_ = declare_parameter<std::string>(
      "depth_topic", "/camera/depth/image_raw");
    publish_ = declare_parameter<bool>("publish", false);
    // 非空时把第一帧的两种方案结果渲染成 PNG 写到这个目录（需已存在）
    dump_dir_ = declare_parameter<std::string>("dump_dir", "");

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // 深度图 30Hz，best_effort 足够（丢一帧无所谓，只测开销）
    rclcpp::QoS qos(1);
    qos.best_effort();
    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
      depth_topic_, qos,
      [this](sensor_msgs::msg::Image::SharedPtr m) {on_depth(m);});
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera/depth/camera_info", qos,
      [this](sensor_msgs::msg::CameraInfo::SharedPtr m) {info_ = m;});

    if (publish_) {
      cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "/bench/height_cloud", 1);
    }

    RCLCPP_INFO(
      get_logger(),
      "基准开始：stride=%d frames=%d 高度带=[%.2f,%.2f]m 距离=[%.2f,%.2f]m "
      "栅格=%.2fm/±%.1fm",
      stride_, frames_, height_min_, height_max_, min_range_, max_range_,
      grid_res_, grid_half_);
  }

private:
  void on_depth(const sensor_msgs::msg::Image::SharedPtr & msg)
  {
    if (done_) {
      return;
    }
    if (msg->encoding != "16UC1" && msg->encoding != "mono16") {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "深度图编码 %s，期望 16UC1",
        msg->encoding.c_str());
      return;
    }
    if (!info_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "还没收到 camera_info");
      return;
    }

    // ---- 阶段 0：取 TF（这是真实链路的一部分，必须计入）----
    Eigen::Isometry3d to_base;
    if (!lookup(msg->header.frame_id, msg->header.stamp, to_base)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "拿不到 %s -> %s 的 TF，跳过这一帧",
        msg->header.frame_id.c_str(), target_frame_.c_str());
      return;
    }

    const auto t_all = Clock::now();

    // ---- 阶段 1：深度图 -> 相机系 xyz ----
    const auto t_conv = Clock::now();
    std::vector<Eigen::Vector3f> cam_pts;
    const int pixels = reproject(*msg, cam_pts);
    const double conv_ms = ms_since(t_conv);

    // ---- 阶段 2：变换到 base_footprint ----
    const auto t_tf = Clock::now();
    const Eigen::Matrix3f rot = to_base.rotation().cast<float>();
    const Eigen::Vector3f trans = to_base.translation().cast<float>();
    std::vector<Eigen::Vector3f> base_pts;
    base_pts.reserve(cam_pts.size());
    for (const auto & p : cam_pts) {
      base_pts.push_back(rot * p + trans);
    }
    const double tf_ms = ms_since(t_tf);

    // ---- 阶段 3（方案 A）：高度带过滤，产出点云 ----
    const auto t_a = Clock::now();
    std::vector<Eigen::Vector3f> band_pts;
    band_pts.reserve(base_pts.size() / 4);
    for (const auto & p : base_pts) {
      if (p.z() >= height_min_ && p.z() <= height_max_) {
        band_pts.push_back(p);
      }
    }
    const double a_ms = ms_since(t_a);

    // ---- 阶段 3（方案 B）：投影进 2.5D 栅格 ----
    const auto t_b = Clock::now();
    const int gw = static_cast<int>(std::lround(2.0 * grid_half_ / grid_res_));
    if (static_cast<int>(grid_.size()) != gw * gw) {
      grid_.assign(static_cast<size_t>(gw) * gw, 0);
    } else {
      std::fill(grid_.begin(), grid_.end(), 0);
    }
    int marked = 0;
    const double inv_res = 1.0 / grid_res_;
    for (const auto & p : base_pts) {
      if (p.z() < height_min_ || p.z() > height_max_) {
        continue;
      }
      const int gx = static_cast<int>(std::lround((p.x() + grid_half_) * inv_res));
      const int gy = static_cast<int>(std::lround((p.y() + grid_half_) * inv_res));
      if (gx < 0 || gy < 0 || gx >= gw || gy >= gw) {
        continue;
      }
      auto & cell = grid_[static_cast<size_t>(gy) * gw + gx];
      if (!cell) {
        cell = 1;
        ++marked;
      }
    }
    const double b_ms = ms_since(t_b);

    const double total_ms = ms_since(t_all);

    // ---- 累计 ----
    conv_.add(conv_ms); tf_.add(tf_ms);
    a_.add(a_ms); b_.add(b_ms); total_.add(total_ms);
    pts_raw_.add(static_cast<double>(pixels));
    pts_band_.add(static_cast<double>(band_pts.size()));
    cells_.add(static_cast<double>(marked));
    ++count_;

    if (publish_ && cloud_pub_) {
      publish_band_cloud(msg->header.stamp, band_pts);
    }

    // 把这一帧的两种方案结果都存成 PNG，用于直观对比。
    // 只在 dump_dir 非空时做（默认关，不干扰计时）。
    if (!dump_dir_.empty() && !dumped_) {
      dump_visual(base_pts, band_pts, gw);
      dumped_ = true;
    }

    if (count_ % 20 == 0 && count_ < frames_) {
      RCLCPP_INFO(
        get_logger(), "  已跑 %d 帧，最近一帧 %.1f ms（A %.1f / B %.1f，点 %zu）",
        count_, total_ms, a_ms, b_ms, band_pts.size());
    }
    if (count_ >= frames_) {
      done_ = true;
      report();
    }
  }

  // 深度图 -> 相机光学系 xyz。返回参与计算的像素数。
  int reproject(const sensor_msgs::msg::Image & msg,
    std::vector<Eigen::Vector3f> & out)
  {
    const double fx = info_->k[0];
    const double fy = info_->k[4];
    const double cx = info_->k[2];
    const double cy = info_->k[5];
    if (fx <= 0.0 || fy <= 0.0) {
      return 0;
    }
    // 深度单位：Astra 给的是毫米。按 info 里没有单位字段，约定 0.001。
    constexpr double kUnits = 0.001;
    const auto lo = static_cast<uint16_t>(std::max(0.0, std::floor(min_range_ / kUnits)));
    const auto hi = static_cast<uint16_t>(
      std::min(65535.0, std::floor(max_range_ / kUnits)));

    const int width = static_cast<int>(msg.width);
    const int height = static_cast<int>(msg.height);
    out.clear();
    // 估个容量：按 stride 抽样后的总像素数，实际会少一些（无效深度被跳过）
    const int est = (width / stride_) * (height / stride_);
    out.reserve(static_cast<size_t>(est));

    for (int v = 0; v < height; v += stride_) {
      // row 指针按 msg.step 走，避免行尾 padding 算错
      const auto * row = reinterpret_cast<const uint16_t *>(
        msg.data.data() + static_cast<size_t>(v) * msg.step);
      const float fy_ = static_cast<float>(fy);
      const float cy_ = static_cast<float>(cy);
      const float y_cam = (static_cast<float>(v) - cy_) / fy_;
      for (int u = 0; u < width; u += stride_) {
        const uint16_t raw = row[u];
        if (raw < lo || raw > hi) {
          continue;
        }
        const float z = static_cast<float>(raw) * static_cast<float>(kUnits);
        const float x = (static_cast<float>(u) - static_cast<float>(cx)) * z /
          static_cast<float>(fx);
        out.emplace_back(x, y_cam * z, z);
      }
    }
    return static_cast<int>(out.size());
  }

  bool lookup(const std::string & from, const rclcpp::Time & stamp,
    Eigen::Isometry3d & out)
  {
    if (from == target_frame_) {
      out = Eigen::Isometry3d::Identity();
      return true;
    }
    try {
      const auto tf = tf_buffer_->lookupTransform(
        target_frame_, from, stamp, rclcpp::Duration::from_seconds(0.10));
      out = Eigen::Isometry3d::Identity();
      out.translation() << tf.transform.translation.x,
        tf.transform.translation.y, tf.transform.translation.z;
      out.linear() = Eigen::Quaterniond(
        tf.transform.rotation.w, tf.transform.rotation.x,
        tf.transform.rotation.y, tf.transform.rotation.z).toRotationMatrix();
      return true;
    } catch (const std::exception &) {
      return false;
    }
  }

  // 把这一帧的两种方案结果渲染成俯视 PNG，直观对比。
  // 输出三张同尺寸的俯视图（车在画面中心，x 朝上、y 朝右）：
  //   A_band_cloud.png —— 灰=所有反投影点，橙=高度带内的点（方案A 的原料）
  //   B_grid.png       —— 2.5D 栅格（方案B 的输出，被占据的格子就是障碍）
  //   C_compare.png    —— 两者叠加：橙点 + 红框
  void dump_visual(const std::vector<Eigen::Vector3f> & all_base,
    const std::vector<Eigen::Vector3f> & band, int gw)
  {
    const int px_per_cell = 20;
    const int side = gw * px_per_cell;
    const double scale = px_per_cell / grid_res_;

    auto to_px = [&](float x, float y, int & px, int & py) {
        px = static_cast<int>((grid_half_ - y) * scale);
        py = static_cast<int>((grid_half_ - x) * scale);
        return px >= 0 && py >= 0 && px < side && py < side;
      };

    cv::Mat a_img(side, side, CV_8UC3, cv::Scalar(18, 20, 26));
    for (const auto & p : all_base) {
      int px = 0, py = 0;
      if (!to_px(p.x(), p.y(), px, py)) {continue;}
      a_img.at<cv::Vec3b>(py, px) = cv::Vec3b(70, 70, 70);
    }
    for (const auto & p : band) {
      int px = 0, py = 0;
      if (!to_px(p.x(), p.y(), px, py)) {continue;}
      a_img.at<cv::Vec3b>(py, px) = cv::Vec3b(0, 165, 255);
    }
    cv::drawMarker(a_img, cv::Point(side / 2, side / 2),
      cv::Scalar(0, 255, 0), cv::MARKER_TRIANGLE_UP, 14, 2);
    cv::putText(a_img, "A: band cloud  grey=all  orange=in band",
      cv::Point(8, 22), cv::FONT_HERSHEY_SIMPLEX, 0.45,
      cv::Scalar(200, 200, 200), 1);

    cv::Mat b_img(side, side, CV_8UC3, cv::Scalar(18, 20, 26));
    cv::Mat c_img = a_img.clone();
    int drawn = 0;
    for (int gy = 0; gy < gw; ++gy) {
      for (int gx = 0; gx < gw; ++gx) {
        if (!grid_[static_cast<size_t>(gy) * gw + gx]) {continue;}
        const float wx = static_cast<float>(gx * grid_res_ - grid_half_);
        const float wy = static_cast<float>(gy * grid_res_ - grid_half_);
        // 栅格索引是 (x+half)/res，这里按格子中心画方块
        int px = 0, py = 0;
        const float cx = static_cast<float>(gx * grid_res_ - grid_half_);
        const float cy = static_cast<float>(gy * grid_res_ - grid_half_);
        if (!to_px(cx, cy, px, py)) {continue;}
        cv::rectangle(b_img,
          cv::Point(px - px_per_cell / 2, py - px_per_cell / 2),
          cv::Point(px + px_per_cell / 2, py + px_per_cell / 2),
          cv::Scalar(255, 120, 0), -1);
        cv::rectangle(c_img,
          cv::Point(px - px_per_cell / 2, py - px_per_cell / 2),
          cv::Point(px + px_per_cell / 2, py + px_per_cell / 2),
          cv::Scalar(80, 80, 255), 1);
        (void)wx; (void)wy;
        ++drawn;
      }
    }
    cv::drawMarker(b_img, cv::Point(side / 2, side / 2),
      cv::Scalar(0, 255, 0), cv::MARKER_TRIANGLE_UP, 14, 2);
    cv::putText(b_img, "B: 2.5D grid  0.05m cells",
      cv::Point(8, 22), cv::FONT_HERSHEY_SIMPLEX, 0.45,
      cv::Scalar(200, 200, 200), 1);
    cv::putText(c_img, "C: overlay  orange=points  red=grid",
      cv::Point(8, 22), cv::FONT_HERSHEY_SIMPLEX, 0.45,
      cv::Scalar(200, 200, 200), 1);

    cv::imwrite(dump_dir_ + "/A_band_cloud.png", a_img);
    cv::imwrite(dump_dir_ + "/B_grid.png", b_img);
    cv::imwrite(dump_dir_ + "/C_compare.png", c_img);
    RCLCPP_INFO(
      get_logger(),
      "可视化已写入 %s/ (A_band_cloud, B_grid, C_compare)，"
      "俯视 %.1f×%.1f m，绿三角=车，栅格 %d 个",
      dump_dir_.c_str(), 2.0 * grid_half_, 2.0 * grid_half_, drawn);
  }

  void publish_band_cloud(const rclcpp::Time & stamp,
    const std::vector<Eigen::Vector3f> & pts)
  {
    if (pts.empty()) {
      return;
    }
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = target_frame_;
    sensor_msgs::PointCloud2Modifier mod(cloud);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(pts.size());
    sensor_msgs::PointCloud2Iterator<float> ix(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iy(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iz(cloud, "z");
    for (const auto & p : pts) {
      *ix = p.x(); *iy = p.y(); *iz = p.z();
      ++ix; ++iy; ++iz;
    }
    cloud_pub_->publish(cloud);
  }

  void report()
  {
    const double fps = 30.0;      // 相机输出帧率，用来折算 CPU
    RCLCPP_INFO(get_logger(), "==================== 基准结果 ====================");
    RCLCPP_INFO(
      get_logger(), "样本 %zu 帧，stride=%d（每 %d 个像素取 1 个）",
      count_, stride_, stride_);
    RCLCPP_INFO(
      get_logger(), "有效深度点：%.0f 个/帧（反投影后）", pts_raw_.avg());
    RCLCPP_INFO(
      get_logger(), "高度带内点：%.0f 个/帧（占 %.1f%%）",
      pts_band_.avg(),
      pts_raw_.avg() > 0 ? pts_band_.avg() * 100.0 / pts_raw_.avg() : 0.0);
    RCLCPP_INFO(
      get_logger(), "--- 各阶段耗时（ms）---");
    RCLCPP_INFO(
      get_logger(), "  反投影      avg %6.2f  p95 %6.2f  max %6.2f",
      conv_.avg(), conv_.p95(), conv_.max());
    RCLCPP_INFO(
      get_logger(), "  TF 变换     avg %6.2f  p95 %6.2f",
      tf_.avg(), tf_.p95());
    RCLCPP_INFO(
      get_logger(), "  方案A 高度过滤 avg %6.2f  p95 %6.2f",
      a_.avg(), a_.p95());
    RCLCPP_INFO(
      get_logger(), "  方案B 栅格投影 avg %6.2f  p95 %6.2f（%0.f 格被标记）",
      b_.avg(), b_.p95(), cells_.avg());
    RCLCPP_INFO(get_logger(), "--- 合计 ---");
    RCLCPP_INFO(
      get_logger(), "  单帧总计    avg %6.2f  p95 %6.2f",
      total_.avg(), total_.p95());
    // 折算成「占一个 CPU 核的百分比」：每帧 t 毫秒 x 30Hz
    const double core_a = (conv_.avg() + tf_.avg() + a_.avg()) * fps / 10.0;
    const double core_b = (conv_.avg() + tf_.avg() + b_.avg()) * fps / 10.0;
    RCLCPP_INFO(
      get_logger(), "等效 CPU（按 %.0fHz 折算，单核百分比）：", fps);
    RCLCPP_INFO(get_logger(), "  方案A 高度点云   %.1f%% 单核", core_a);
    RCLCPP_INFO(get_logger(), "  方案B 2.5D 栅格  %.1f%% 单核", core_b);
    RCLCPP_INFO(
      get_logger(),
      "参考：astra_camera_node 当前约 68%% 单核、vision_node 约 31%% 单核");
    RCLCPP_INFO(get_logger(), "================================================");
  }

  // 参数
  int stride_ = 2;
  int frames_ = 100;
  double height_min_ = 0.02;
  double height_max_ = 0.20;
  double min_range_ = 0.15;
  double max_range_ = 4.0;
  double grid_res_ = 0.05;
  double grid_half_ = 1.5;
  std::string target_frame_ = "base_footprint";
  std::string depth_topic_ = "/camera/depth/image_raw";
  bool publish_ = false;
  std::string dump_dir_;
  bool dumped_ = false;

  // 状态
  bool done_ = false;
  int count_ = 0;
  sensor_msgs::msg::CameraInfo::SharedPtr info_;
  std::vector<uint8_t> grid_;

  // 统计
  Stats conv_, tf_, a_, b_, total_, pts_raw_, pts_band_, cells_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DepthBenchNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}