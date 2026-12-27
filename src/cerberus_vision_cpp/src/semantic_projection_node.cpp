// 语义障碍投影节点（C++ 版，移植自 scripts/semantic_projection_node.py）。
//
// 职责边界（与 Python 版完全一致，只做一件事）：
//   - 不做检测（vision_node 做）
//   - 不做跟踪（byte_tracker_node 做，输出 /cerberus/tracks）
//   - 不做避障决策（Nav2 做）
//   - 不直接发 /cmd_vel（底盘做）
//
// 链路：
//   /camera/color/image_raw    -> vision_node       -> /cerberus/detections
//   /cerberus/detections       -> byte_tracker_node -> /cerberus/tracks
//   /camera/depth/image_raw    -> 本节点  }         -> /semantic_obstacles
//   /camera/color/camera_info  -> 本节点  }            /semantic_obstacles_static
//
// 为什么从 Python 换成 C++（2026-11-23）：
//   深度图路线每帧要在检测框 ROI 里做反投影、分位数过滤、TF 变换，
//   点云路线更是要扫 307200 点。numpy 虽已向量化，但全部在 GIL 里跑，
//   实测占板子 CPU 的大头。本移植保持话题、参数名、输出语义逐行对齐，
//   yaml 配置无需改动。
//
// 算法（与 Python 版一致）：
//   1. 检测框裁深度 ROI（或点云逐点投影回图像平面），框内点即目标深度采样。
//   2. 取近端分位数（默认 15%）作为表面距离，只保留 +depth_band 以内的点，
//      把框里带进来的背景剔掉。
//   3. 表面点转到 base_frame，按高度裁掉地面和天花板后发布。
//   4. 按类别在目标 xy 处铺地面足迹补「相机看不到的部分」；
//      有 track_id 且估出速度时足迹是沿速度方向拉伸的椭圆。
//   5. 深度回波不足时按框底边 + 相机高度做单目地面兜底（mono_fallback）。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <set>
#include <unordered_set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "cerberus_msgs/msg/detection_array.hpp"
#include "cv_bridge/cv_bridge.h"
#include "eigen3/Eigen/Core"
#include "eigen3/Eigen/Geometry"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "tf2/time.h"
#include "tf2/utils.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{

using DetectionArrayMsg = cerberus_msgs::msg::DetectionArray;
using DetectionMsg = cerberus_msgs::msg::Detection;
using CameraInfoMsg = sensor_msgs::msg::CameraInfo;
using ImageMsg = sensor_msgs::msg::Image;
using PointCloud2Msg = sensor_msgs::msg::PointCloud2;
using PointFieldMsg = sensor_msgs::msg::PointField;

// 单个 track 的恒速运动状态：时刻 + 车体系位置 + 低通速度
struct TrackMotion
{
  double stamp = 0.0;
  double x = 0.0;
  double y = 0.0;
  double vx = 0.0;
  double vy = 0.0;
};

// 小工具：numpy 语义对齐 -----------------------------------------------

// np.percentile(..., method='linear')：排序后线性插值
double percentile_linear(std::vector<float> values, double p)
{
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const double idx = (static_cast<double>(values.size()) - 1.0) * p / 100.0;
  const size_t lo = static_cast<size_t>(std::floor(idx));
  const size_t hi = static_cast<size_t>(std::ceil(idx));
  if (lo == hi) {
    return static_cast<double>(values[lo]);
  }
  const double frac = idx - static_cast<double>(lo);
  return static_cast<double>(values[lo]) * (1.0 - frac) +
         static_cast<double>(values[hi]) * frac;
}

// np.median：偶数个取中间两者平均
double median(std::vector<float> values)
{
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const size_t n = values.size();
  if (n % 2 == 1) {
    return static_cast<double>(values[n / 2]);
  }
  return 0.5 * (static_cast<double>(values[n / 2 - 1]) +
                static_cast<double>(values[n / 2]));
}

double clip(double value, double limit)
{
  return std::max(-limit, std::min(limit, value));
}

double stamp_seconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

std::string lower_case(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) {return std::tolower(c); });
  return s;
}

std::string trim(const std::string & s)
{
  const auto begin = s.find_first_not_of(" \t\n\r");
  if (begin == std::string::npos) {
    return "";
  }
  const auto end = s.find_last_not_of(" \t\n\r");
  return s.substr(begin, end - begin + 1);
}

class SemanticProjectionNode final : public rclcpp::Node
{
public:
  SemanticProjectionNode()
  : Node("semantic_projection"), tf_buffer_(std::make_unique<tf2_ros::Buffer>(get_clock())),
    tf_listener_(std::make_unique<tf2_ros::TransformListener>(*tf_buffer_))
  {
    // ===== 输入话题 =====
    detections_topic_ = declare_parameter<std::string>(
      "detections_topic", "/cerberus/detections");
    // 配准后的纯 xyz 点云（不是彩色点云）：本节点只用 xyz。
    pointcloud_topic_ = declare_parameter<std::string>(
      "pointcloud_topic", "/camera/depth/points");
    // 【2026-11-05】深度来源默认 image：点云路线单帧 4.92MB、占 DDS 带宽，
    // 把驱动挤到 57% CPU；深度图只有 0.61MB 且只需裁框内 ROI。
    depth_source_ = lower_case(trim(declare_parameter<std::string>("depth_source", "image")));
    if (depth_source_ != "image" && depth_source_ != "cloud") {
      throw std::runtime_error(
              "depth_source must be 'image' or 'cloud', got '" + depth_source_ + "'");
    }
    depth_topic_ = declare_parameter<std::string>(
      "depth_topic", "/camera/depth/image_raw");
    // 16UC1 单位换算：0.001 = 毫米转米
    depth_units_ = declare_parameter<double>("depth_units", 0.001);
    camera_info_topic_ = declare_parameter<std::string>(
      "camera_info_topic", "/camera/color/camera_info");
    output_topic_ = declare_parameter<std::string>("output_topic", "/semantic_obstacles");
    // 静态类别专用话题；置空 = 不发布（省 DDS）
    static_output_topic_ = trim(declare_parameter<std::string>(
          "static_output_topic", "/semantic_obstacles_static"));
    // 【2026-12-12 B 方案】合成地面足迹（圆盘/椭圆）单独一个话题。
    //
    // 为什么必须拆开：footprint_block() 铺的不是真实回波，而是「目标脚下的
    // 占位圆盘」—— 半径 0.5~1.0m（margin_person=1.0）的实心片。它在
    // /semantic_obstacles 里和真实表面点混在一起，后果是：
    //   1) 该源必须 clearing: False（不能拿合成点做射线清除，会把真实
    //      障碍一起擦掉），于是它 mark 的格子【永远不清】；
    //   2) 目标走了以后那些格子还在 → local_costmap 累积出大片假障碍。
    //      实测：1623 格致命(45.1%)，机器人脚下 cost=237，
    //      而激光最近回波在 0.62m 外。关掉本层直接归零。
    //   3) follow 侧也踩过同一个坑（见 cerberus_follow_cpp/obstacle.hpp
    //      注释："那个节点会在每个目标脚下铺一片半径 1.0m 的实心地面圆盘，
    //      跟随对象本人就会在车前 0m 处产生障碍，直接把跟随锁死"）。
    //
    // 拆分后：
    //   /semantic_obstacles      只含【真实深度表面点】→ costmap 可以
    //                            clearing: True，鬼影能被射线清掉；
    //   /semantic_obstacles_disc 只含【合成足迹】→ costmap 用
    //                            marking: True / clearing: False，
    //                            并且配一个看门狗（见 nav2_params 注释）。
    // 置空 = 不发布（不需要占位时彻底关掉，省 DDS 与 CPU）。
    disc_topic_ = trim(declare_parameter<std::string>(
          "disc_topic", "/semantic_obstacles_disc"));
    // 输出坐标系：必须 x 朝前、y 朝左、z 朝上
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    tf_timeout_ = declare_parameter<double>("tf_timeout", 0.05);
    // 发布时把时间戳前推，避免 costmap 的 TF 外插判丢整帧
    stamp_delay_ = declare_parameter<double>("stamp_delay", 0.05);

    // ===== 处理节奏与几何过滤 =====
    process_rate_ = declare_parameter<double>("process_rate", 10.0);
    min_range_ = declare_parameter<double>("min_range", 0.30);
    max_range_ = declare_parameter<double>("max_range", 6.0);
    min_points_ = static_cast<int>(declare_parameter<int64_t>("min_points", 12));
    near_percentile_ = declare_parameter<double>("near_percentile", 15.0);
    depth_band_ = declare_parameter<double>("depth_band", 0.60);
    detection_timeout_ = declare_parameter<double>("detection_timeout", 2.0);
    // 空帧短暂沿用最近一次非空结果，防代价地图 0/几千点闪烁
    detection_hold_ = declare_parameter<double>("detection_hold", 0.4);

    // ===== 语义增强：置信度与跟踪一致性 =====
    // 【2026-12-12 新增 min_confidence】
    //
    // 背景：摄像头前 2m 内空无一物，YOLO 仍稳定报出 3~4 个 suitcase
    // （置信度 0.30~0.62）。这些假阳性会在代价地图上铺合成足迹，
    // 污染局部图（实测机器人自身格 cost=253）。
    //
    // 为什么不直接抬 vision_params 的 confidence_threshold：
    //   那个参数的下游是 ByteTrack，两阶段关联要靠低分框做二次匹配。
    //   实测把它抬到 0.50 后，follow_person 的 track_id 每 8~40 秒
    //   换一个（11->13->15->18->20->21），跟随即刻重新锁定，
    //   表现为「不跟随人了」。
    //
    // 所以两个阈值分工不同，不能合并：
    //   vision 侧 0.30     —— 保证跟踪器拿得到低分框，轨迹不断；
    //   本节点 min_confidence —— 只在「要不要往代价地图铺障碍」上把关。
    // 0.50 的依据：实测假阳性 9 个样本里 7 个 < 0.50；
    // 而真实目标置信度通常 0.7+（实测真人 person conf=0.86~0.87）。
    min_confidence_ = declare_parameter<double>("min_confidence", 0.50);
    low_confidence_ = declare_parameter<double>("low_confidence", 0.55);
    low_confidence_margin_scale_ = declare_parameter<double>(
      "low_confidence_margin_scale", 0.6);
    track_min_hits_ = static_cast<int>(declare_parameter<int64_t>("track_min_hits", 3));

    // ===== 跟踪输入 =====
    tracks_topic_ = declare_parameter<std::string>("tracks_topic", "/cerberus/tracks");
    tracks_timeout_ = declare_parameter<double>("tracks_timeout", 1.0);

    // ===== 时变椭圆 =====
    ellipse_enabled_ = declare_parameter<bool>("ellipse_enabled", true);
    ellipse_horizon_ = declare_parameter<double>("ellipse_horizon", 0.9);
    ellipse_max_major_ = declare_parameter<double>("ellipse_max_major", 1.40);
    ellipse_min_speed_ = declare_parameter<double>("ellipse_min_speed", 0.15);
    velocity_alpha_ = declare_parameter<double>("velocity_alpha", 0.45);
    velocity_clip_ = declare_parameter<double>("velocity_clip", 2.0);

    // ===== 真实表面点 =====
    publish_surface_points_ = declare_parameter<bool>("publish_surface_points", true);
    surface_min_height_ = declare_parameter<double>("surface_min_height", 0.02);
    surface_max_height_ = declare_parameter<double>("surface_max_height", 1.80);
    surface_stride_ = static_cast<int>(declare_parameter<int64_t>("surface_stride", 2));

    // ===== 地面足迹圆盘 =====
    disc_enabled_ = declare_parameter<bool>("disc_enabled", true);
    disc_height_ = declare_parameter<double>("disc_height", 0.10);
    point_spacing_ = declare_parameter<double>("point_spacing", 0.10);

    // ===== 单目地面兜底 =====
    mono_fallback_ = declare_parameter<bool>("mono_fallback", true);
    camera_height_ = declare_parameter<double>("camera_height", 0.140);
    mono_min_below_px_ = declare_parameter<double>("mono_min_below_px", 8.0);
    mono_max_range_ = declare_parameter<double>("mono_max_range", 2.5);
    // 【2026-12-12】单目兜底的最小可信距离。
    //
    // mono_center() 用的是 distance = fy * camera_height / below，
    // below 是框底边到光心的行数。这个公式在近距【极不稳定】：
    // below 稍有误差，distance 就成倍变化（反比关系）。
    // 实测：摄像头前 2m 内空无一物，YOLO 仍报出 bicycle
    //   置信度低 + 深度无回波 → 走 mono → 算出 0.34m
    //   → footprint_block 铺半径 0.42m 圆盘 → 边缘压到车身 (0.02m)。
    //
    // 设计上 0.45m 以内本来就是【超声波】负责的区间
    // （见 ultrasonic_cloud_node 与 nav2_params 里 ultrasound 源的注释：
    //   “深度相机是结构光，近距 <0.45m 有中心盲区”）。
    // 所以单目兜底在这么近的距离上给出的结论既不可信、也不需要。
    // 取 0.60m：0.45m 盲区余量 + 一点过渡。
    mono_min_range_ = declare_parameter<double>("mono_min_range", 0.60);

    // ===== 按类别包络 =====
    margin_person_ = declare_parameter<double>("margin_person", 1.0);
    margin_bicycle_ = declare_parameter<double>("margin_bicycle", 0.7);
    margin_car_ = declare_parameter<double>("margin_car", 0.7);
    margin_default_ = declare_parameter<double>("margin_default", 0.5);
    margin_static_ = declare_parameter<double>("margin_static", 0.18);

    // ===== 低处障碍层（2026-12-09）=====
    // 雷达扫描平面在 22.2cm 高（car_v3），下面的东西（纸箱、地锁、门槛、鞋、
    // 椅子横档）全都看不见；语义层又只有 YOLO 认得的类别才有障碍点。
    // 所以这里补一层「不做识别、只按高度裁剪」的深度点云：
    // 深度图 -> 反投影 -> 变换到 base_frame -> 只留 low_min_z~low_max_z
    // -> 体素降采样 -> 发布 PointCloud2，交给 costmap 当普通观测源。
    //
    // 为什么必须降采样：全分辨率一帧有 11600 个高度带内点（实测），
    // 30Hz 就是 35 万点/秒，ObstacleLayer 的射线追踪会被压垮。
    // 0.05m 体素降到几百点后，costmap 开销与现有语义层同量级。
    low_obstacle_enabled_ = declare_parameter<bool>("low_obstacle_enabled", true);
    low_obstacle_topic_ = declare_parameter<std::string>(
      "low_obstacle_topic", "/low_obstacles");
    // 高度带：0.02 是防止地面噪声，0.24 略高于雷达平面(0.222)好让两层衔接上
    low_min_z_ = declare_parameter<double>("low_min_z", 0.02);
    low_max_z_ = declare_parameter<double>("low_max_z", 0.24);
    low_min_range_ = declare_parameter<double>("low_min_range", 0.20);
    low_max_range_ = declare_parameter<double>("low_max_range", 3.0);
    // 体素边长；0.05 与 costmap 分辨率一致，再小就是给 costmap 找麻烦
    low_voxel_ = declare_parameter<double>("low_voxel", 0.05);
    // 像素抽样步长。2 = 每 4 个像素取 1；实测 stride=2 反投影 1ms
    low_stride_ = std::max(1, static_cast<int>(
      declare_parameter<int64_t>("low_stride", 2)));
    // 单帧最多发多少点（兜底，防止极端场景爆量）
    low_max_points_ = std::max(1, static_cast<int>(
      declare_parameter<int64_t>("low_max_points", 800)));
    if (low_obstacle_enabled_ && low_max_z_ <= low_min_z_) {
      throw std::runtime_error("low_max_z 必须大于 low_min_z");
    }

    auto to_class_set = [this](const std::string & name, const std::vector<std::string> & dflt) {
        std::set<std::string> out;
        for (const auto & raw : declare_parameter(name, dflt)) {
          auto item = lower_case(trim(raw));
          if (!item.empty()) {
            out.insert(item);
          }
        }
        return out;
      };
    ellipse_classes_ = to_class_set("ellipse_classes", {"person", "bicycle"});
    static_classes_ = to_class_set(
      "static_classes",
      {"chair", "couch", "bench", "suitcase", "backpack", "dining table", "potted plant"});
    max_objects_ = static_cast<int>(declare_parameter<int64_t>("max_objects", 8));

    if (process_rate_ <= 0.0) {
      throw std::runtime_error("process_rate must be positive");
    }
    if (max_range_ <= min_range_) {
      throw std::runtime_error("max_range must be greater than min_range");
    }
    if (point_spacing_ <= 0.0) {
      throw std::runtime_error("point_spacing must be positive");
    }
    if (surface_stride_ < 1) {
      throw std::runtime_error("surface_stride must be at least 1");
    }
    if (base_frame_.find("optical") != std::string::npos) {
      RCLCPP_WARN(
        get_logger(),
        "base_frame=\"%s\" 是光学坐标系（z 朝前、y 朝下），disc_height / "
        "surface_*_height 这两组“高度”参数会失去意义。正式使用请改回 base_footprint。",
        base_frame_.c_str());
    }

    // ===== 订阅 =====
    // camera_info：reliable/volatile/depth1
    camera_info_sub_ = create_subscription<CameraInfoMsg>(
      camera_info_topic_, rclcpp::QoS(1),
      std::bind(&SemanticProjectionNode::on_camera_info, this, std::placeholders::_1));
    detections_sub_ = create_subscription<DetectionArrayMsg>(
      detections_topic_, 10,
      std::bind(&SemanticProjectionNode::on_detections, this, std::placeholders::_1));
    tracks_sub_ = create_subscription<DetectionArrayMsg>(
      tracks_topic_, 10,
      std::bind(&SemanticProjectionNode::on_tracks, this, std::placeholders::_1));
    // 点云/深度图：best_effort depth1，30Hz 不需要重传，只要最新一帧
    const auto sensor_qos = rclcpp::QoS(1).best_effort();
    if (depth_source_ == "image") {
      depth_sub_ = create_subscription<ImageMsg>(
        depth_topic_, sensor_qos,
        std::bind(&SemanticProjectionNode::on_depth, this, std::placeholders::_1));
    } else {
      cloud_sub_ = create_subscription<PointCloud2Msg>(
        pointcloud_topic_, sensor_qos,
        std::bind(&SemanticProjectionNode::on_cloud, this, std::placeholders::_1));
    }

    // ===== 发布 =====
    publisher_ = create_publisher<PointCloud2Msg>(output_topic_, 10);
    if (!static_output_topic_.empty()) {
      static_publisher_ = create_publisher<PointCloud2Msg>(static_output_topic_, 10);
    }
    if (!disc_topic_.empty()) {
      disc_publisher_ = create_publisher<PointCloud2Msg>(disc_topic_, 10);
    }
    if (low_obstacle_enabled_) {
      low_publisher_ = create_publisher<PointCloud2Msg>(low_obstacle_topic_, 10);
    }
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / process_rate_),
      std::bind(&SemanticProjectionNode::process, this));

    const std::string source =
      (depth_source_ == "image") ? ("image=" + depth_topic_) : ("cloud=" + pointcloud_topic_);
    const std::string static_note =
      static_publisher_ ? ("，静态子集 -> " + static_output_topic_) : "，静态子集未发布";
    RCLCPP_INFO(
      get_logger(), "semantic projection started (C++): detections=%s %s info=%s -> %s "
      "(base_frame=%s)%s",
      detections_topic_.c_str(), source.c_str(), camera_info_topic_.c_str(),
      output_topic_.c_str(), base_frame_.c_str(), static_note.c_str());
  }

private:
  // ------------------------------------------------------------------ 回调

  void on_camera_info(const CameraInfoMsg::SharedPtr msg)
  {
    camera_info_ = msg;
    if (!intrinsics_logged_) {
      intrinsics_logged_ = true;
      RCLCPP_INFO(
        get_logger(), "camera intrinsics: %ux%u fx=%.1f fy=%.1f cx=%.1f cy=%.1f",
        msg->width, msg->height, msg->k[0], msg->k[4], msg->k[2], msg->k[5]);
    }
  }

  void on_detections(const DetectionArrayMsg::SharedPtr msg)
  {
    detections_ = msg;
    remember(msg, false);
  }

  void on_tracks(const DetectionArrayMsg::SharedPtr msg)
  {
    // ByteTrack 的输出：同一份检测，多了 track_id 与像素速度
    tracks_ = msg;
    tracks_stamp_ = get_clock()->now();
    remember(msg, true);
  }

  // 记住最近一次非空检测，供 detection_hold 沿用；
  // from_tracks 时同时累计每个 track_id 的连续命中帧数（track_min_hits）。
  void remember(const DetectionArrayMsg::SharedPtr & msg, bool from_tracks)
  {
    if (!msg->detections.empty()) {
      last_detections_ = msg;
      last_detections_at_ = get_clock()->now();
    }
    if (!from_tracks) {
      return;
    }
    const double now_s = get_clock()->now().seconds();
    for (const auto & detection : msg->detections) {
      const uint32_t track_id = detection.track_id;
      if (track_id) {
        ++track_hits_[track_id];
        track_hits_at_[track_id] = now_s;   // 【PV-3】记录最近一次命中时间
      }
    }
    // 【PV-3】track_hits_ 必须独立回收：静态类/低置信/too-close 目标从不进
    // track_motion_，只靠 prune_tracks() 的 size>=32 条件时这些键永不回收，
    // 长时运行内存持续增长。这里按 3s 无命中限幅清理。
    if (track_hits_.size() > 64) {
      for (auto it = track_hits_.begin(); it != track_hits_.end();) {
        const auto at = track_hits_at_.find(it->first);
        if (at == track_hits_at_.end() || now_s - at->second > 3.0) {
          track_hits_at_.erase(it->first);
          it = track_hits_.erase(it);
        } else {
          ++it;
        }
      }
    }
  }

  void on_cloud(const PointCloud2Msg::SharedPtr msg)
  {
    // 只保留最新一帧，处理端按 process_rate 取用；积压直接丢掉。
    cloud_ = msg;
    ++sequence_;
  }

  void on_depth(const ImageMsg::SharedPtr msg)
  {
    // 收一帧深度图，只保最新。
    if (msg->encoding != "16UC1" && msg->encoding != "mono16") {
      if (!depth_warned_) {
        depth_warned_ = true;
        RCLCPP_ERROR(
          get_logger(), "%s 编码是 %s，期望 16UC1（毫米）。语义投影需要真实深度，"
          "rgb8/bgr8 的调试图不能用。", depth_topic_.c_str(), msg->encoding.c_str());
      }
      return;
    }
    // step 可能大于 width*2（行尾 padding），按 step 解再裁宽。
    // 回调与定时器同线程串行执行（默认单线程 executor），无需加锁；
    // 但消息出回调后缓冲区会被释放，这里必须持有引用计数。
    try {
      depth_view_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_16UC1);
    } catch (const cv_bridge::Exception & exc) {
      if (!depth_warned_) {
        depth_warned_ = true;
        RCLCPP_ERROR(get_logger(), "解析 %s 失败：%s", depth_topic_.c_str(), exc.what());
      }
      return;
    }
    depth_stamp_ = msg->header.stamp;
    depth_frame_ = msg->header.frame_id;
    ++depth_sequence_;
  }

  // ------------------------------------------------------------------ 主循环

  void process()
  {
    if (depth_source_ == "image") {
      process_from_image();
      return;
    }
    if (sequence_ == processed_sequence_) {
      // 一直没收到点云：多半是话题名不对（驱动 remap 过），提示一次
      if (!cloud_warned_ && sequence_ == 0) {
        const double waited = (get_clock()->now() - start_time_).seconds();
        if (waited > 5.0) {
          cloud_warned_ = true;
          RCLCPP_WARN(
            get_logger(), "5s 内没收到 %s 的点云。请确认 astra_camera 已启动，且带 "
            "depth_registration:=true 和 enable_point_cloud:=true（彩色点云不算，"
            "本节点用 xyz）；用 ros2 topic list | grep points 看实际话题名。",
            pointcloud_topic_.c_str());
        }
      }
      return;
    }
    if (!cloud_ || !camera_info_) {
      return;
    }
    processed_sequence_ = sequence_;
    const auto stamp = cloud_->header.stamp;

    std::vector<DetectionMsg> detections = fresh_detections();
    if (detections.empty()) {
      // 没检测到东西也要发空云，否则代价地图上会残留上一次的标记
      publish_cloud(stamp, {}, nullptr);
      return;
    }

    // 解析整帧 xyz（按 point_step/offset 直读，不做逐点转换）
    std::vector<Eigen::Vector3f> xyz;
    if (!parse_cloud(*cloud_, xyz)) {
      publish_cloud(stamp, {}, nullptr);
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 10000, "%s 缺少 x/y/z 字段，无法投影",
        pointcloud_topic_.c_str());
      return;
    }

    const double fx = camera_info_->k[0];
    const double fy = camera_info_->k[4];
    const double cx = camera_info_->k[2];
    const double cy = camera_info_->k[5];
    if (fx <= 0.0 || fy <= 0.0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "camera_info 内参无效（fx/fy <= 0），跳过");
      return;
    }

    // 有效点 + 像素坐标一次算完（等价 numpy 的向量化）
    std::vector<Eigen::Vector3f> valid_points;
    std::vector<float> pixel_u, pixel_v;
    valid_points.reserve(xyz.size());
    pixel_u.reserve(xyz.size());
    pixel_v.reserve(xyz.size());
    for (const auto & p : xyz) {
      const float d = p.z();
      if (!std::isfinite(d) || !(d > min_range_) || !(d < max_range_)) {
        continue;
      }
      valid_points.push_back(p);
      pixel_u.push_back(static_cast<float>(fx * p.x() / d + cx));
      pixel_v.push_back(static_cast<float>(fy * p.y() / d + cy));
    }
    if (valid_points.empty()) {
      publish_cloud(stamp, {}, nullptr);
      return;
    }

    Eigen::Isometry3d transform;
    const bool have_tf = lookup_transform(cloud_->header.frame_id, stamp, transform);
    const double stamp_s = stamp_seconds(stamp);
    prune_tracks(stamp_s);

    std::vector<Eigen::Vector3f> points;
    std::vector<Eigen::Vector3f> static_points;
    // B 方案：合成地面足迹单独走一个话题（见 disc_topic_ 注释）
    std::vector<Eigen::Vector3f> disc_cloud;
    std::string summaries;
    const size_t n_obj = std::min<size_t>(detections.size(), max_objects_);
    for (size_t di = 0; di < n_obj; ++di) {
      const auto & detection = detections[di];
      // 低置信检测完全不参与代价地图（见 min_confidence_ 声明处的注释）。
      // 注意这里只影响「铺不铺障碍」，不影响 vision 侧的检测输出与跟踪，
      // 所以跟随链路仍然能看到低分框。
      if (detection.confidence < min_confidence_) {
        continue;
      }
      // 框内点
      std::vector<size_t> inside;
      for (size_t i = 0; i < valid_points.size(); ++i) {
        if (pixel_u[i] >= detection.x_min && pixel_u[i] <= detection.x_max &&
          pixel_v[i] >= detection.y_min && pixel_v[i] <= detection.y_max)
        {
          inside.push_back(i);
        }
      }
      if (inside.size() < static_cast<size_t>(min_points_)) {
        continue;
      }
      // 只留近端那一层，去掉框里带进来的背景
      std::vector<float> depths;
      depths.reserve(inside.size());
      for (const size_t i : inside) {
        depths.push_back(valid_points[i].z());
      }
      const double near = percentile_linear(depths, near_percentile_);
      std::vector<Eigen::Vector3f> selected;
      selected.reserve(inside.size());
      for (size_t j = 0; j < inside.size(); ++j) {
        if (depths[j] <= near + depth_band_) {
          selected.push_back(valid_points[inside[j]]);
        }
      }
      if (selected.size() < static_cast<size_t>(min_points_)) {
        continue;
      }

      Eigen::Vector3d center_cam = cam_median(selected);
      const double distance = center_cam.norm();
      if (!have_tf) {
        // TF 未就绪：仍把距离打出来，方便排查，但不发错误的点
        summaries += (summaries.empty() ? "" : " | ");
        summaries += detection.class_name + "@" + fmt2(distance) + "m(no-tf)";
        continue;
      }
      const Eigen::Vector3d center_base = transform * center_cam;
      const double margin = footprint_radius(detection);
      const bool is_static_class = is_static(detection.class_name);

      // 同 process_from_image：目标中心落在车体占地内时不铺合成足迹。
      // 详见另一处的长注释。car_v3 外接圆半径 hypot(0.200,0.192)=0.277m。
      constexpr double kSelfRadius = 0.30;
      const bool inside_self = std::hypot(center_base.x(), center_base.y()) < kSelfRadius;
      if (inside_self) {
        summaries += (summaries.empty() ? "" : " | ");
        summaries += detection.class_name + "@" + fmt2(distance) + "m(too-close)";
      }

      if (disc_enabled_ && !inside_self) {
        std::vector<Eigen::Vector3f> block;
        footprint_block(detection, center_base, stamp_s, block);
        if (!block.empty()) {
          // 合成足迹 → 独立话题：它不是真实回波，混入主话题会导致
          // 主源必须 clearing: False，从而累积鬼影。
          append(disc_cloud, block);
          if (is_static_class) {
            append(static_points, block);
          }
        }
      }
      if (publish_surface_points_) {
        std::vector<Eigen::Vector3f> sampled;
        surface_points(selected, transform, sampled);
        if (!sampled.empty()) {
          append(points, sampled);
          if (is_static_class) {
            append(static_points, sampled);
          }
        }
      }
      summaries += (summaries.empty() ? "" : " | ");
      summaries += detection.class_name + "@" + fmt2(distance) + "m xy=(" +
        fmt2(center_base.x()) + "," + fmt2(center_base.y()) + ") r=" + fmt2(margin);
    }

    log_result(summaries, points);
    publish_cloud(stamp, points, has_static() ? &static_points : nullptr, &disc_cloud);
  }

  void process_from_image()
  {
    // 深度图路线：直接裁检测框 ROI，再反投影成相机光学系 3D 点。
    // 比点云路线省掉整帧 307200 点的解析和「3D 反推像素」，只处理框内像素。
    if (depth_sequence_ == processed_depth_) {
      if (!depth_timeout_warned_ && depth_sequence_ == 0) {
        const double waited = (get_clock()->now() - start_time_).seconds();
        if (waited > 5.0) {
          depth_timeout_warned_ = true;
          RCLCPP_WARN(
            get_logger(), "5s 内没收到 %s 的深度图。请确认 astra_camera 已启动且带 "
            "depth_registration:=true；用 ros2 topic list | grep depth 看实际话题名。",
            depth_topic_.c_str());
        }
      }
      return;
    }
    if (!depth_view_ || !camera_info_) {
      return;
    }
    processed_depth_ = depth_sequence_;
    const auto stamp = depth_stamp_;
    const std::string frame = depth_frame_;
    const double stamp_s = stamp_seconds(stamp);
    prune_tracks(stamp_s);

    /* 低处障碍层先算，而且**不依赖检测结果** —— 这正是它存在的理由：
       semantic 只覆盖 YOLO 认得出且置信度够的类别，
       而会撞上的往往是没认出来的纸箱/地锁/门槛。
       放在 detections.empty() 的提前返回之前，才能做到「每帧都发」。 */
    if (low_obstacle_enabled_) {
      publish_low_obstacles(frame, stamp);
    }

    std::vector<DetectionMsg> detections = fresh_detections();
    if (detections.empty()) {
      // 空云要同时发给静态话题：全局图只订它，不带空包就会一直留着旧椅子
      static const std::vector<Eigen::Vector3f> kEmpty;
      publish_cloud(stamp, {}, has_static() ? &kEmpty : nullptr);
      return;
    }

    const double fx = camera_info_->k[0];
    const double fy = camera_info_->k[4];
    const double cx = camera_info_->k[2];
    const double cy = camera_info_->k[5];
    if (fx <= 0.0 || fy <= 0.0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "camera_info 内参无效（fx/fy <= 0），跳过");
      return;
    }

    Eigen::Isometry3d transform;
    const bool have_tf = lookup_transform(frame, stamp, transform);
    const cv::Mat & img = depth_view_->image;  // 16UC1，可能带行尾 padding
    const int width = img.cols;
    const int height = img.rows;
    // 先换算成原始整数单位再比较，避免整幅 ROI 转 float 的开销
    // 【P3】lo 也要夹到 65535 上界，否则 min_range_ 异常大时 uint16_t 截断回绕
    const auto lo = static_cast<uint16_t>(
      std::min(65535.0, std::max(0.0, std::floor(min_range_ / depth_units_))));
    const auto hi = static_cast<uint16_t>(std::min(65535.0, std::floor(max_range_ / depth_units_)));

    std::vector<Eigen::Vector3f> points;
    std::vector<Eigen::Vector3f> static_points;
    // B 方案：合成地面足迹单独走一个话题（见 disc_topic_ 注释）
    std::vector<Eigen::Vector3f> disc_cloud;
    std::string summaries;
    const size_t n_obj = std::min<size_t>(detections.size(), max_objects_);
    for (size_t di = 0; di < n_obj; ++di) {
      const auto & detection = detections[di];
      // 低置信检测完全不参与代价地图（见 min_confidence_ 声明处的注释）
      if (detection.confidence < min_confidence_) {
        continue;
      }
      const int u0 = std::max(0, static_cast<int>(std::floor(detection.x_min)));
      const int u1 = std::min(width - 1, static_cast<int>(std::ceil(detection.x_max)));
      const int v0 = std::max(0, static_cast<int>(std::floor(detection.y_min)));
      const int v1 = std::min(height - 1, static_cast<int>(std::ceil(detection.y_max)));
      if (u1 <= u0 || v1 <= v0) {
        continue;
      }

      // ROI 内 [lo,hi] 的深度反投影成相机系点
      std::vector<Eigen::Vector3f> selected;
      {
        std::vector<float> zs;
        std::vector<Eigen::Vector3f> candidate;
        for (int v = v0; v <= v1; ++v) {
          const uint16_t * row = img.ptr<uint16_t>(v);
          for (int u = u0; u <= u1; ++u) {
            const uint16_t raw = row[u];
            if (raw < lo || raw > hi) {
              continue;
            }
            const float z = static_cast<float>(raw) * static_cast<float>(depth_units_);
            const float x = (static_cast<float>(u) - static_cast<float>(cx)) * z /
              static_cast<float>(fx);
            const float y = (static_cast<float>(v) - static_cast<float>(cy)) * z /
              static_cast<float>(fy);
            candidate.emplace_back(x, y, z);
            zs.push_back(z);
          }
        }
        if (candidate.size() >= static_cast<size_t>(min_points_)) {
          // 只留近端那一层，去掉框里带进来的背景（判据与点云路线一致）
          const double near = percentile_linear(zs, near_percentile_);
          for (size_t i = 0; i < candidate.size(); ++i) {
            if (candidate[i].z() <= near + depth_band_) {
              selected.push_back(candidate[i]);
            }
          }
          if (selected.size() < static_cast<size_t>(min_points_)) {
            selected.clear();
          }
        }
      }

      // 深度回波不足（深色/网面/太远/玻璃）：走单目地面兜底。
      const bool mono = selected.empty();
      Eigen::Vector3d center_cam(0.0, 0.0, 0.0);
      if (mono) {
        if (!mono_center(detection, fx, fy, cx, cy, center_cam)) {
          summaries += (summaries.empty() ? "" : " | ");
          summaries += detection.class_name + "@no-depth";
          continue;
        }
      } else {
        center_cam = cam_median(selected);
      }

      const double distance = center_cam.norm();
      if (!have_tf) {
        summaries += (summaries.empty() ? "" : " | ");
        summaries += detection.class_name + "@" + fmt2(distance) + "m(no-tf)";
        continue;
      }
      const Eigen::Vector3d center_base = transform * center_cam;
      const double margin = footprint_radius(detection);
      const bool is_static_class = is_static(detection.class_name);

      // 【2026-12-12 关键修复】目标中心落在车体自身占地内时，不铺合成足迹。
      //
      // 实测 /semantic_obstacles_disc 出现过以 (0,0) 为圆心、半径 0.29m
      // 的实心圆盘（16 个点全在机器人脚下 0.03~0.29m），不是真实障碍，
      // 而是某个检测目标的中心被算到了车体原点。disc 源在 costmap 里是
      // clearing: False，铺到车身内就永远擦不掉：致命格 2000+(55%)、
      // 机器人自身格 cost=253，而激光最近真实回波在 0.58m 外。
      //   car_v3 footprint 外接圆半径 = hypot(0.200, 0.192) = 0.277m，取 0.30m。
      // 只丢弃【足迹】；真实表面点照常发（可信回波，且 semantic 源
      // clearing: True 能自清）。
      constexpr double kSelfRadius = 0.30;
      const bool inside_self = std::hypot(center_base.x(), center_base.y()) < kSelfRadius;
      if (inside_self) {
        summaries += (summaries.empty() ? "" : " | ");
        summaries += detection.class_name + "@" + fmt2(distance) + "m(too-close)";
      }

      if (disc_enabled_ && !inside_self) {
        std::vector<Eigen::Vector3f> block;
        footprint_block(detection, center_base, stamp_s, block);
        if (!block.empty()) {
          // 合成足迹 → 独立话题：它不是真实回波，混入主话题会导致
          // 主源必须 clearing: False，从而累积鬼影。
          append(disc_cloud, block);
          if (is_static_class) {
            append(static_points, block);
          }
        }
      }
      if (publish_surface_points_ && !mono) {
        std::vector<Eigen::Vector3f> sampled;
        surface_points(selected, transform, sampled);
        if (!sampled.empty()) {
          // 真实深度回波：留在主话题。这个源可以 clearing: True，
          // 目标离开后射线清除能立刻擦掉，不留鬼影。
          append(points, sampled);
          if (is_static_class) {
            append(static_points, sampled);
          }
        }
      }
      summaries += (summaries.empty() ? "" : " | ");
      summaries += detection.class_name + "@" + fmt2(distance) + "m xy=(" +
        fmt2(center_base.x()) + "," + fmt2(center_base.y()) + ") r=" + fmt2(margin) +
        (mono ? "(mono)" : "");
    }

    log_result(summaries, points);
    publish_cloud(stamp, points, has_static() ? &static_points : nullptr, &disc_cloud);
  }

  // ------------------------------------------------------------------ 检测选择

  // 取最新一帧检测。优先用带 track_id 的跟踪结果；跟踪节点没启动时自动退回
  // detections_topic（此时只有圆盘，功能不退化）。
  std::vector<DetectionMsg> fresh_detections()
  {
    DetectionArrayMsg::SharedPtr message;
    if (tracks_ && !tracks_->detections.empty()) {
      const double age = (get_clock()->now() - tracks_stamp_).seconds();
      if (age <= tracks_timeout_) {
        message = tracks_;
      }
    }
    if (!message) {
      message = detections_;
    }
    if (!message || message->detections.empty()) {
      // 空帧不立即清空：短暂沿用最近一次非空结果。否则 YOLO 偶尔漏检一帧就发
      // 一次空点云，代价地图与 DWB 都跟着抖。
      const double held_age =
        last_detections_ ? (get_clock()->now() - last_detections_at_).seconds() : 1e300;
      if (last_detections_ && held_age <= detection_hold_) {
        message = last_detections_;
      } else {
        return {};
      }
    }
    if (!message || message->detections.empty()) {
      return {};
    }
    const auto stamp = message->header.stamp;
    if (stamp.sec == 0 && stamp.nanosec == 0) {
      return stable_detections(message->detections);
    }
    const double age = (get_clock()->now() - rclcpp::Time(stamp)).seconds();
    if (age > detection_timeout_) {
      return {};
    }
    return stable_detections(message->detections);
  }

  // 过滤掉还没通过 track_min_hits 的新轨迹，降低单帧误检的占位。
  // track_id=0（跟踪节点没起或目标未关联）的检测不过滤，否则没装 ByteTrack
  // 时整套语义避障会直接失效。
  std::vector<DetectionMsg> stable_detections(const std::vector<DetectionMsg> & detections) const
  {
    if (track_min_hits_ <= 1) {
      return detections;
    }
    std::vector<DetectionMsg> stable;
    stable.reserve(detections.size());
    for (const auto & detection : detections) {
      const uint32_t track_id = detection.track_id;
      if (track_id == 0) {
        stable.push_back(detection);
        continue;
      }
      const auto it = track_hits_.find(track_id);
      if (it != track_hits_.end() && it->second >= track_min_hits_) {
        stable.push_back(detection);
      }
    }
    return stable;
  }

  // ------------------------------------------------------------------ 语义规则

  bool is_static(const std::string & class_name) const
  {
    return static_classes_.count(lower_case(trim(class_name))) > 0;
  }

  double margin_for(const std::string & class_name) const
  {
    if (class_name == "person") {
      return margin_person_;
    }
    if (class_name == "bicycle") {
      return margin_bicycle_;
    }
    if (class_name == "car" || class_name == "motorbike" || class_name == "bus" ||
      class_name == "truck")
    {
      return margin_car_;
    }
    return margin_default_;
  }

  // 只有白名单内的类别允许用椭圆（人流/车流）。
  bool ellipse_allowed(const std::string & class_name) const
  {
    return ellipse_classes_.count(lower_case(trim(class_name))) > 0;
  }

  // 足迹半径：会动的类按安全包络，静态类只补遮挡缺口；
  // 置信度低于 low_confidence 时整体收缩，避免误检把过道整块吃掉。
  double footprint_radius(const DetectionMsg & detection) const
  {
    double radius = ellipse_allowed(detection.class_name) ?
      margin_for(detection.class_name) : margin_static_;
    if (detection.confidence < low_confidence_) {
      radius *= low_confidence_margin_scale_;
    }
    return radius;
  }

  // 深度缺失时的单目地面兜底：用检测框底边 + 相机高度估距离。
  // 针孔模型：Z = fy*h/(v_bottom-cy)；贴地平线时 Z 发散，所以要求底边至少比
  // cy 低 mono_min_below_px 像素。误差 ±0.3m，只用小半径圆盘，不参与椭圆。
  bool mono_center(
    const DetectionMsg & detection, double fx, double fy, double cx, double cy,
    Eigen::Vector3d & out) const
  {
    if (!mono_fallback_ || fx <= 0.0 || fy <= 0.0) {
      return false;
    }
    const double below = static_cast<double>(detection.y_max) - cy;
    if (below < mono_min_below_px_) {
      return false;
    }
    const double distance = fy * camera_height_ / below;
    // 近于 mono_min_range_ 的结论不可信（公式在近距反比放大误差），
    // 而且这一段本来就归超声波管。详见 mono_min_range_ 声明处的注释。
    if (distance < mono_min_range_) {
      return false;
    }
    if (!(min_range_ <= distance && distance <= std::min(max_range_, mono_max_range_))) {
      return false;
    }
    const double u = 0.5 * (static_cast<double>(detection.x_min) +
      static_cast<double>(detection.x_max));
    out = Eigen::Vector3d((u - cx) * distance / fx, camera_height_, distance);
    return true;
  }

  // ------------------------------------------------------------------ 足迹几何

  // 按 track_id 估车体系恒速；还不确定时 usable=false。
  // 不用卡尔曼：目标运动模型就是常速，两次观测差分加一阶低通足够。
  bool velocity_for(const DetectionMsg & detection, const Eigen::Vector3d & center_base,
    double stamp_s, double & vx, double & vy)
  {
    const uint32_t track_id = detection.track_id;
    vx = vy = 0.0;
    if (track_id == 0 || stamp_s <= 0.0) {
      return false;
    }
    // 对齐 Python 的 dict.get()：只有已有历史轨迹才做差分；
    // 不能用 operator[]，它会默认构造出「伪历史」。
    const auto it = track_motion_.find(track_id);
    bool usable = false;
    if (it != track_motion_.end()) {
      const TrackMotion previous = it->second;
      const double dt = stamp_s - previous.stamp;
      if (dt > 0.03 && dt < 1.5) {
        const double measured_x = clip((center_base.x() - previous.x) / dt, velocity_clip_);
        const double measured_y = clip((center_base.y() - previous.y) / dt, velocity_clip_);
        vx = previous.vx + velocity_alpha_ * (measured_x - previous.vx);
        vy = previous.vy + velocity_alpha_ * (measured_y - previous.vy);
        usable = true;
      }
      // 间隔过长（丢帧/切模式）：旧差分没意义，速度清零重新起算
    }
    track_motion_[track_id] = TrackMotion{stamp_s, center_base.x(), center_base.y(), vx, vy};
    return usable;
  }

  // 清掉超过 3s 没更新的轨迹，否则长时运行会一直涨内存。
  void prune_tracks(double stamp_s)
  {
    if (track_motion_.size() < 32) {
      return;
    }
    for (auto it = track_motion_.begin(); it != track_motion_.end();) {
      if (stamp_s - it->second.stamp > 3.0) {
        track_hits_.erase(it->first);
        track_hits_at_.erase(it->first);
        it = track_motion_.erase(it);
      } else {
        ++it;
      }
    }
  }

  // 预生成半径 radius 的地面圆盘采样点（按 point_spacing 铺满），缓存。
  // 按值返回：缓存可能被别处 clear，绝不向外返回引用。
  std::vector<Eigen::Vector2d> disc_points(double radius)
  {
    if (radius <= 0.0) {
      return {};
    }
    const auto cached = disc_cache_.find(radius);
    if (cached != disc_cache_.end()) {
      return cached->second;
    }
    std::vector<Eigen::Vector2d> pts;
    pts.emplace_back(0.0, 0.0);  // 中心点
    const int rings = std::max(1, static_cast<int>(std::ceil(radius / point_spacing_)));
    for (int ring = 1; ring <= rings; ++ring) {
      const double ring_radius = radius * ring / rings;
      const int count = std::max(
        6, static_cast<int>(std::ceil(2.0 * M_PI * ring_radius / point_spacing_)));
      for (int i = 0; i < count; ++i) {  // np.linspace(..., endpoint=False)
        const double angle = 2.0 * M_PI * i / count;
        pts.emplace_back(ring_radius * std::cos(angle), ring_radius * std::sin(angle));
      }
    }
    auto result = disc_cache_.emplace(radius, std::move(pts));
    return result.first->second;
  }

  // 沿 heading 拉伸的椭圆采样点。采样密度按 Ramanujan 周长的弧长分配，
  // 保证任意位置点距 <= point_spacing（等角度采样会在长轴两端留缝）。
  std::vector<Eigen::Vector2d> ellipse_points(double major, double minor, double heading)
  {
    if (major <= 0.0 || minor <= 0.0) {
      return {};
    }
    const int bucket = static_cast<int>(std::lround(heading / (M_PI / 12.0)));  // 15° 一档
    const auto key = std::make_tuple(
      static_cast<long>(std::lround(major * 100.0)),
      static_cast<long>(std::lround(minor * 100.0)), bucket);
    const auto cached = ellipse_cache_.find(key);
    if (cached != ellipse_cache_.end()) {
      return cached->second;
    }
    const double angle = bucket * (M_PI / 12.0);
    const double cos_a = std::cos(angle);
    const double sin_a = std::sin(angle);
    std::vector<Eigen::Vector2d> pts;
    pts.emplace_back(0.0, 0.0);
    const int rings = std::max(1, static_cast<int>(std::ceil(major / point_spacing_)));
    for (int ring = 1; ring <= rings; ++ring) {
      const double ratio = static_cast<double>(ring) / rings;
      const double ring_major = major * ratio;
      const double ring_minor = minor * ratio;
      const double perimeter = M_PI * (3.0 * (ring_major + ring_minor) -
        std::sqrt((3.0 * ring_major + ring_minor) * (ring_major + 3.0 * ring_minor)));
      const int count = std::max(8, static_cast<int>(std::ceil(perimeter / point_spacing_)));
      for (int i = 0; i < count; ++i) {
        const double phase = 2.0 * M_PI * i / count;
        const double local_x = ring_major * std::cos(phase);
        const double local_y = ring_minor * std::sin(phase);
        pts.emplace_back(local_x * cos_a - local_y * sin_a, local_x * sin_a + local_y * cos_a);
      }
    }
    if (ellipse_cache_.size() > 128) {
      ellipse_cache_.clear();
    }
    auto result = ellipse_cache_.emplace(key, std::move(pts));
    return result.first->second;
  }

  // 按类别铺地面足迹，返回 base_frame 下的点。
  // 会动的（ellipse_classes）：半长轴 = 包络 + 速度 × 半个时域，中心前移；
  // 静态的：只铺 margin_static 小圆盘补「腿之间/被挡住的那块」。
  // 速度估不出来（track_id=0 / 刚出现 / 站着不动）时退回圆盘。
  void footprint_block(
    const DetectionMsg & detection, const Eigen::Vector3d & center_base, double stamp_s,
    std::vector<Eigen::Vector3f> & out)
  {
    const double margin = footprint_radius(detection);
    double center_x = center_base.x();
    double center_y = center_base.y();

    std::vector<Eigen::Vector2d> footprint;
    // 只有白名单内的类才允许椭圆：静态类无论估到什么速度都只铺小圆盘补洞，
    // 几何交给 surface points，不让方向噪声变成一根长条。
    if (ellipse_enabled_ && ellipse_allowed(detection.class_name)) {
      double vx = 0.0;
      double vy = 0.0;
      if (velocity_for(detection, center_base, stamp_s, vx, vy)) {
        const double speed = std::hypot(vx, vy);
        if (speed >= ellipse_min_speed_) {
          const double shift = 0.5 * ellipse_horizon_;
          const double major = std::min(margin + speed * shift, ellipse_max_major_);
          center_x += vx * shift;
          center_y += vy * shift;
          footprint = ellipse_points(major, margin, std::atan2(vy, vx));
        }
      }
    }
    if (footprint.empty()) {
      footprint = disc_points(margin);
    }
    out.clear();
    out.reserve(footprint.size());
    // 【2026-12-12 关键修复】逐点丢弃落在【车体自身占地】内的合成足迹点。
    //
    // 为什么必须逐点过滤，而不是只判目标中心：
    //   实测日志 bicycle@0.34m xy=(0.44,0.02) r=0.42(mono) —— 中心离车心
    //   0.44m（> 0.25m，中心判定放行），但圆盘半径 0.42m，于是边缘点
    //   一直铺到 0.02m，形成一整圈围绕 (0,0) 的实心点（实测最近 16 点
    //   分布在 0.03~0.29m，正好包住车体）。
    //   圆盘是【合成占位】，而 costmap 里 disc 源是 clearing: False，
    //   铺进车身内就永远擦不掉 → local_costmap 致命格 2000+(55%)、
    //   机器人自身格 cost=253，而激光最近真实回波在 0.58m 外。
    //
    // 判据：car_v3 footprint 外接圆半径 = hypot(0.200, 0.192) = 0.277m，
    // 取 0.30m（含履带凸出与定位误差余量）。
    // 语义上这是正确的：车体所在的那块地本来就不该被“障碍”占据 ——
    // 车就在那儿。真正的近距障碍由超声波（0.45m 内唯一可信源）负责。
    constexpr double kSelfRadius = 0.30;
    for (const auto & p : footprint) {
      const double wx = center_x + p.x();
      const double wy = center_y + p.y();
      if (std::hypot(wx, wy) < kSelfRadius) {
        continue;  // 落在车体占地内，丢弃
      }
      out.emplace_back(
        static_cast<float>(wx), static_cast<float>(wy),
        static_cast<float>(disc_height_));
    }
  }

  // 表面点：相机系 -> base_frame，按 z 裁掉地面和上方，再按 stride 抽稀。
  // 顺序与 Python 版一致：先全量变换+过滤，再对过滤结果取每 stride 个
  // （先抽稀后过滤会改变幸存点集）。
  void surface_points(
    const std::vector<Eigen::Vector3f> & selected, const Eigen::Isometry3d & transform,
    std::vector<Eigen::Vector3f> & out) const
  {
    std::vector<Eigen::Vector3f> kept;
    kept.reserve(selected.size());
    for (const auto & p : selected) {
      const Eigen::Vector3d t = transform * p.cast<double>();
      if (t.z() >= surface_min_height_ && t.z() <= surface_max_height_) {
        kept.push_back(t.cast<float>());
      }
    }
    out.clear();
    out.reserve(kept.size() / surface_stride_ + 1);
    for (size_t i = 0; i < kept.size(); i += static_cast<size_t>(surface_stride_)) {
      out.push_back(kept[i]);
    }
  }

  // ------------------------------------------------------------------ 点云 IO

  // PointCloud2 -> (N,3) float32：按 point_step/offset 直读，不逐点转换。
  // 无效深度驱动发的是 NaN，调用方按 isfinite 过滤。
  static bool parse_cloud(const PointCloud2Msg & message, std::vector<Eigen::Vector3f> & out)
  {
    int off_x = -1;
    int off_y = -1;
    int off_z = -1;
    for (const auto & field : message.fields) {
      if (field.name == "x") {off_x = static_cast<int>(field.offset);}
      else if (field.name == "y") {off_y = static_cast<int>(field.offset);}
      else if (field.name == "z") {off_z = static_cast<int>(field.offset);}
    }
    if (off_x < 0 || off_y < 0 || off_z < 0) {
      return false;
    }
    const uint32_t total = message.width * message.height;
    if (total == 0) {
      out.clear();
      return true;
    }
    // 【PV-1】组织化点云（height>1）必须按行寻址：原实现把
    // height>1 && row_step==row_bytes 判为 contiguous，结果所有行都从 base
    // 读第 0 行，整帧点云几何完全失真（安全相关）。统一按
    // base + r*row_step + c*point_step 寻址即可（height<=1 时 r==0 等价）。
    // 同时校验 data 大小，避免畸形/截断帧越界读。
    const size_t row_bytes = static_cast<size_t>(message.width) * message.point_step;
    const size_t needed = static_cast<size_t>(message.row_step) * message.height;
    if (message.row_step < row_bytes ||
      needed > message.data.size() ||
      message.point_step < static_cast<uint32_t>(std::max({off_x, off_y, off_z}) + 4))
    {
      out.clear();
      return false;
    }
    out.resize(total);
    const uint8_t * base = message.data.data();
    for (uint32_t r = 0; r < message.height; ++r) {
      const uint8_t * row = base + static_cast<size_t>(r) * message.row_step;
      for (uint32_t c = 0; c < message.width; ++c) {
        const uint8_t * p = row + static_cast<size_t>(c) * message.point_step;
        float x, y, z;
        std::memcpy(&x, p + off_x, sizeof(float));
        std::memcpy(&y, p + off_y, sizeof(float));
        std::memcpy(&z, p + off_z, sizeof(float));
        out[static_cast<size_t>(r) * message.width + c] = Eigen::Vector3f(x, y, z);
      }
    }
    return true;
  }

  void publish_cloud(
    const builtin_interfaces::msg::Time & stamp, const std::vector<Eigen::Vector3f> & points,
    const std::vector<Eigen::Vector3f> * static_points,
    const std::vector<Eigen::Vector3f> * disc = nullptr)
  {
    rclcpp::Time stamp_time{0, 0, RCL_ROS_TIME};
    if (stamp.sec || stamp.nanosec) {
      stamp_time = rclcpp::Time(stamp);
    } else {
      stamp_time = get_clock()->now();
    }
    const rclcpp::Time delayed = stamp_time - rclcpp::Duration::from_seconds(stamp_delay_);
    publisher_->publish(make_cloud(base_frame_, delayed, points));
    if (static_publisher_ && static_points != nullptr) {
      static_publisher_->publish(make_cloud(base_frame_, delayed, *static_points));
    }
    // 【B 方案】合成足迹单独发布。
    //
    // 即使 disc_enabled_ 打开但当前没有目标，这里也要发【空云】：
    // costmap 侧该源是 clearing: False，只有靠“节点主动发空包 + 另配
    // 一个看门狗 topic”才能把上一帧的占位片擦掉。发空包是零成本的
    // （width=0），而且让下游能区分“没有目标”与“节点挂了”。
    if (disc_publisher_) {
      if (disc != nullptr) {
        disc_publisher_->publish(make_cloud(base_frame_, delayed, *disc));
      } else {
        disc_publisher_->publish(make_cloud(base_frame_, delayed, {}));
      }
    }
  }

  // ------------------------------------------------------------------ 低处障碍层

  // 深度图 -> base_frame 下 0.02~0.20m 高度带内的点，体素降采样后发布。
  //
  // 与 semantic 层的分工：
  //   semantic —— 靠 YOLO 类别 + 地面圆盘，只覆盖认得出的东西
  //   low_obs  —— 纯几何，任何形状的低矮障碍都能看见（纸箱/地锁/门槛/鞋）
  // 两层都进 local_costmap 的 obstacle_layer，互补而不是替代。
  //
  // 体素降采样是必须的：实测全分辨率下一帧 11600 个带内点，
  // 30Hz = 35 万点/秒，ObstacleLayer 的射线追踪会被压垮。
  // 0.05m 体素后典型 200~500 点，与现有语义层同量级。
  void publish_low_obstacles(
    const std::string & camera_frame,
    const builtin_interfaces::msg::Time & stamp)
  {
    if (!low_publisher_ || !depth_view_ || !camera_info_) {
      return;
    }
    const double fx = camera_info_->k[0];
    const double fy = camera_info_->k[4];
    const double cx = camera_info_->k[2];
    const double cy = camera_info_->k[5];
    if (fx <= 0.0 || fy <= 0.0) {
      return;
    }

    // TF：深度相机光学系 -> base_footprint。查不到就这一帧跳过，
    // 不能拿上一次的变换顶替（车在动，坐标会错）。
    Eigen::Isometry3d transform;
    if (!lookup_transform(camera_frame, stamp, transform)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "低处障碍层：拿不到 %s -> %s 的 TF，跳过这一帧",
        camera_frame.c_str(), base_frame_.c_str());
      return;
    }

    const cv::Mat & img = depth_view_->image;   // 16UC1，可能带行尾 padding
    const int width = img.cols;
    const int height = img.rows;
    // 【P3】lo 也要夹到 65535 上界，否则截断回绕
    const auto lo = static_cast<uint16_t>(
      std::min(65535.0, std::max(0.0, std::floor(low_min_range_ / depth_units_))));
    const auto hi = static_cast<uint16_t>(
      std::min(65535.0, std::floor(low_max_range_ / depth_units_)));

    // 体素用「格索引去重」：同一格只留第一次见到的点，
    // 顺便把输出量卡在上限内，避免极端场景爆量。
    struct Key
    {
      int32_t ix, iy, iz;
      bool operator==(const Key & o) const
      {return ix == o.ix && iy == o.iy && iz == o.iz;}
    };
    struct KeyHash
    {
      size_t operator()(const Key & k) const
      {
        return static_cast<size_t>(
          (static_cast<uint64_t>(static_cast<uint32_t>(k.ix)) << 42) ^
          (static_cast<uint64_t>(static_cast<uint32_t>(k.iy)) << 21) ^
          static_cast<uint64_t>(static_cast<uint32_t>(k.iz)));
      }
    };
    std::unordered_set<Key, KeyHash> seen;
    std::vector<Eigen::Vector3f> out;
    out.reserve(1024);
    const double inv_voxel = 1.0 / low_voxel_;

    const Eigen::Matrix3f rot = transform.rotation().cast<float>();
    const Eigen::Vector3f trans = transform.translation().cast<float>();
    const int cap = low_max_points_;

    for (int v = 0; v < height && static_cast<int>(out.size()) < cap;
      v += low_stride_)
    {
      const auto * row = img.ptr<uint16_t>(v);
      for (int u = 0; u < width; u += low_stride_) {
        const uint16_t raw = row[u];
        if (raw < lo || raw > hi) {
          continue;
        }
        const float z =
          static_cast<float>(raw) * static_cast<float>(depth_units_);
        const Eigen::Vector3f p(
          (static_cast<float>(u) - static_cast<float>(cx)) * z /
          static_cast<float>(fx),
          (static_cast<float>(v) - static_cast<float>(cy)) * z /
          static_cast<float>(fy),
          z);
        const Eigen::Vector3f b = rot * p + trans;
        if (b.z() < low_min_z_ || b.z() > low_max_z_) {
          continue;
        }
        const Key key{
          static_cast<int32_t>(std::lround(b.x() * inv_voxel)),
          static_cast<int32_t>(std::lround(b.y() * inv_voxel)),
          static_cast<int32_t>(std::lround(b.z() * inv_voxel))};
        if (!seen.insert(key).second) {
          continue;
        }
        out.push_back(b);
        if (static_cast<int>(out.size()) >= cap) {
          break;
        }
      }
    }

    // 空帧也要发：costmap 靠它清掉上一次的标记，
    // 不然障碍物搬走了地图上还留着鬼影。
    rclcpp::Time stamp_time(stamp);
    const rclcpp::Time delayed =
      (stamp.sec || stamp.nanosec ? stamp_time : get_clock()->now()) -
      rclcpp::Duration::from_seconds(stamp_delay_);
    low_publisher_->publish(make_cloud(base_frame_, delayed, out));

    RCLCPP_DEBUG(
      get_logger(), "低处障碍层：体素 %.2fm，输出 %zu 点",
      low_voxel_, out.size());
    low_last_count_ = out.size();
  }

  static PointCloud2Msg make_cloud(
    const std::string & frame_id, const rclcpp::Time & stamp,
    const std::vector<Eigen::Vector3f> & points)
  {
    PointCloud2Msg message;
    message.header.stamp.sec = static_cast<int32_t>(stamp.seconds());
    message.header.stamp.nanosec = static_cast<uint32_t>(
      (stamp.seconds() - message.header.stamp.sec) * 1e9);
    message.header.frame_id = frame_id;
    message.height = 1;
    message.width = static_cast<uint32_t>(points.size());
    message.fields.resize(3);
    const char * names[3] = {"x", "y", "z"};
    for (int i = 0; i < 3; ++i) {
      message.fields[i].name = names[i];
      message.fields[i].offset = static_cast<uint32_t>(4 * i);
      message.fields[i].datatype = PointFieldMsg::FLOAT32;
      message.fields[i].count = 1;
    }
    message.is_bigendian = false;
    message.point_step = 12;
    message.row_step = 12 * message.width;
    message.is_dense = true;
    message.data.resize(points.size() * 12);
    if (!points.empty()) {
      std::memcpy(message.data.data(), points.data(), message.data.size());
    }
    return message;
  }

  // ------------------------------------------------------------------ TF

  // 先按帧时间戳查，查不到退回 latest（与 Python 的 candidates 循环一致）。
  bool lookup_transform(
    const std::string & source_frame, const builtin_interfaces::msg::Time & stamp,
    Eigen::Isometry3d & out)
  {
    if (source_frame.empty()) {
      return false;
    }
    if (source_frame == base_frame_) {
      out = Eigen::Isometry3d::Identity();
      return true;
    }
    std::vector<tf2::TimePoint> candidates;
    if (stamp.sec || stamp.nanosec) {
      candidates.push_back(
        tf2::TimePoint(std::chrono::nanoseconds(rclcpp::Time(stamp).nanoseconds())));
    }
    candidates.push_back(tf2::TimePointZero);

    std::string last_error = "无候选时间";
    for (const auto target_time : candidates) {
      try {
        const auto transform = tf_buffer_->lookupTransform(
          base_frame_, source_frame, target_time,
          tf2::durationFromSec(tf_timeout_));
        tf_warned_ = false;
        const auto & t = transform.transform.translation;
        const auto & r = transform.transform.rotation;
        out = Eigen::Isometry3d(Eigen::Quaterniond(r.w, r.x, r.y, r.z));
        out.pretranslate(Eigen::Vector3d(t.x, t.y, t.z));
        return true;
      } catch (const tf2::TransformException & error) {
        last_error = error.what();
      }
    }
    if (!tf_warned_) {
      tf_warned_ = true;
      RCLCPP_WARN(
        get_logger(), "TF %s -> %s 不可用（%s）。请确认 cerberus_description 已启动"
        "（提供 base_footprint -> camera_link）；单独运行 semantic_projection.launch.py "
        "会补上这段静态 TF。", source_frame.c_str(), base_frame_.c_str(),
        last_error.c_str());
    }
    return false;
  }

  // ------------------------------------------------------------------ 杂项

  static Eigen::Vector3d cam_median(const std::vector<Eigen::Vector3f> & selected)
  {
    std::vector<float> xs, ys, zs;
    xs.reserve(selected.size());
    ys.reserve(selected.size());
    zs.reserve(selected.size());
    for (const auto & p : selected) {
      xs.push_back(p.x());
      ys.push_back(p.y());
      zs.push_back(p.z());
    }
    return Eigen::Vector3d(median(xs), median(ys), median(zs));
  }

  static void append(std::vector<Eigen::Vector3f> & dst, const std::vector<Eigen::Vector3f> & src)
  {
    dst.insert(dst.end(), src.begin(), src.end());
  }

  void log_result(const std::string & summaries, const std::vector<Eigen::Vector3f> & points)
  {
    if (!summaries.empty()) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000, "semantic: %s -> %zu pts",
        summaries.c_str(), points.size());
    } else if (points.empty() && !empty_warned_) {
      empty_warned_ = true;
      RCLCPP_INFO(
        get_logger(), "semantic: 检测框内没有足够的有效深度点（目标太近/太远，或点云"
        "没做 depth_registration），本次不发障碍");
    }
  }

  bool has_static() const {return static_publisher_ != nullptr;}

  static std::string fmt2(double v)
  {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.2f", v);
    return buf;
  }

  // ------------------------------------------------------------------ 参数

  std::string detections_topic_, pointcloud_topic_, depth_source_, depth_topic_;
  std::string camera_info_topic_, output_topic_, static_output_topic_, base_frame_;
  std::string tracks_topic_;
  double depth_units_{0.001}, tf_timeout_{0.05}, stamp_delay_{0.05};
  double process_rate_{10.0}, min_range_{0.30}, max_range_{6.0};
  int min_points_{12};
  double near_percentile_{15.0}, depth_band_{0.60};
  double detection_timeout_{2.0}, detection_hold_{0.4};
  double low_confidence_{0.55}, low_confidence_margin_scale_{0.6};
  // 低于此置信度的检测【完全不参与】代价地图（见声明处的长注释）
  double min_confidence_{0.50};
  int track_min_hits_{3};
  double tracks_timeout_{1.0};
  bool ellipse_enabled_{true};
  double ellipse_horizon_{0.9}, ellipse_max_major_{1.40}, ellipse_min_speed_{0.15};
  double velocity_alpha_{0.45}, velocity_clip_{2.0};
  bool publish_surface_points_{true};
  double surface_min_height_{0.02}, surface_max_height_{1.80};
  int surface_stride_{2};
  bool disc_enabled_{true};
  double disc_height_{0.10}, point_spacing_{0.10};
  bool mono_fallback_{true};
  double camera_height_{0.140}, mono_min_below_px_{8.0}, mono_max_range_{2.5};
  // 单目兜底的最小可信距离（近于它直接放弃，交给超声波）
  double mono_min_range_{0.60};
  double margin_person_{1.0}, margin_bicycle_{0.7}, margin_car_{0.7};
  double margin_default_{0.5}, margin_static_{0.18};
  std::set<std::string> ellipse_classes_, static_classes_;
  int max_objects_{8};

  // ------------------------------------------------------------------ 状态

  CameraInfoMsg::SharedPtr camera_info_;
  DetectionArrayMsg::SharedPtr detections_, tracks_, last_detections_;
  PointCloud2Msg::SharedPtr cloud_;
  cv_bridge::CvImageConstPtr depth_view_;
  builtin_interfaces::msg::Time depth_stamp_;
  std::string depth_frame_;
  rclcpp::Time tracks_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_detections_at_{0, 0, RCL_ROS_TIME};
  rclcpp::Time start_time_{get_clock()->now()};

  uint64_t sequence_{0}, processed_sequence_{0};
  uint64_t depth_sequence_{0}, processed_depth_{0};
  bool intrinsics_logged_{false}, tf_warned_{false};
  bool depth_warned_{false}, depth_timeout_warned_{false};
  bool empty_warned_{false}, cloud_warned_{false};

  std::map<double, std::vector<Eigen::Vector2d>> disc_cache_;
  std::map<std::tuple<long, long, int>, std::vector<Eigen::Vector2d>> ellipse_cache_;
  std::unordered_map<uint32_t, TrackMotion> track_motion_;
  std::unordered_map<uint32_t, int> track_hits_;
  std::unordered_map<uint32_t, double> track_hits_at_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<CameraInfoMsg>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<DetectionArrayMsg>::SharedPtr detections_sub_, tracks_sub_;
  rclcpp::Subscription<ImageMsg>::SharedPtr depth_sub_;
  rclcpp::Subscription<PointCloud2Msg>::SharedPtr cloud_sub_;
  rclcpp::Publisher<PointCloud2Msg>::SharedPtr publisher_, static_publisher_;
  // B 方案：合成地面足迹的独立发布者（空串 = 不发布）
  rclcpp::Publisher<PointCloud2Msg>::SharedPtr disc_publisher_;

  // ---- 低处障碍层 ----
  rclcpp::Publisher<PointCloud2Msg>::SharedPtr low_publisher_;
  bool low_obstacle_enabled_ = true;
  std::string low_obstacle_topic_ = "/low_obstacles";
  // B 方案：合成足迹话题（默认 /semantic_obstacles_disc；空串 = 关）
  std::string disc_topic_ = "/semantic_obstacles_disc";
  double low_min_z_ = 0.02;
  double low_max_z_ = 0.24;
  double low_min_range_ = 0.20;
  double low_max_range_ = 3.0;
  double low_voxel_ = 0.05;
  int low_stride_ = 2;
  int low_max_points_ = 800;
  size_t low_last_count_ = 0;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<SemanticProjectionNode>());
  } catch (const std::exception & exc) {
    RCLCPP_FATAL(rclcpp::get_logger("semantic_projection"), "启动失败：%s", exc.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
