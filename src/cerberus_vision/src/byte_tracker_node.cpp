// ByteTrack 跟踪节点。1:1 移植自 byte_tracker_node.py。
#include "cerberus_vision/byte_tracker_node.hpp"

#include <algorithm>
#include <set>
#include <stdexcept>
#include <cmath>
#include <vector>

namespace cerberus_vision
{
namespace
{
double stamp_seconds(const builtin_interfaces::msg::Time & t)
{
  return static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1e-9;
}
}  // namespace

ByteTrackerNode::ByteTrackerNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("byte_tracker", options)
{
  detections_topic_ = declare_parameter<std::string>(
    "detections_topic", "/cerberus/detections");
  tracks_topic_ = declare_parameter<std::string>(
    "tracks_topic", "/cerberus/tracks");

  const double track_activation_threshold = declare_parameter<double>(
    "track_activation_threshold", 0.35);
  const int lost_track_buffer = static_cast<int>(
    declare_parameter<int>("lost_track_buffer", 30));
  const double minimum_matching_threshold = declare_parameter<double>(
    "minimum_matching_threshold", 0.80);
  // ByteTrack 内部 max_time_lost = frame_rate/30 * lost_track_buffer。
  // 必须填【实际推理帧率】而不是相机帧率：填小了轨迹丢得太快
  // （人转身一次就换 ID），填大了旧轨迹赖着不走（ID 串人）。
  // vision_node 的 infer_interval 默认 3 -> 实测 10~15Hz，取 12。
  const double frame_rate = declare_parameter<double>("frame_rate", 12.0);

  match_iou_ = declare_parameter<double>("match_iou", 0.20);
  velocity_alpha_ = declare_parameter<double>("velocity_alpha", 0.50);
  velocity_clip_ = declare_parameter<double>("velocity_clip", 4000.0);

  if (frame_rate <= 0.0) {
    throw std::invalid_argument("frame_rate must be positive");
  }
  if (velocity_alpha_ < 0.0 || velocity_alpha_ > 1.0) {
    throw std::invalid_argument("velocity_alpha must be within [0, 1]");
  }

  tracker_ = std::make_unique<ByteTrack>(
    track_activation_threshold, lost_track_buffer,
    minimum_matching_threshold, frame_rate);

  pub_ = create_publisher<cerberus_msgs::msg::DetectionArray>(tracks_topic_, 10);
  sub_ = create_subscription<cerberus_msgs::msg::DetectionArray>(
    detections_topic_, 10,
    [this](const cerberus_msgs::msg::DetectionArray & msg) {
      on_detections(msg);
    });

  RCLCPP_INFO(
    get_logger(),
    "ByteTrack ready: %s -> %s  rate=%.0fHz activate=%.2f buffer=%d "
    "match_iou=%.2f",
    detections_topic_.c_str(), tracks_topic_.c_str(), frame_rate,
    track_activation_threshold, lost_track_buffer, match_iou_);
}

void ByteTrackerNode::update_motion(
  int track_id, double stamp_s, double cx, double cy, double & vx, double & vy)
{
  vx = 0.0;
  vy = 0.0;
  const auto it = motion_.find(track_id);
  if (it != motion_.end()) {
    const Motion & prev = it->second;
    const double dt = stamp_s - prev.stamp;
    // dt 太小时差值被噪声放大，太大说明中间断过（此时旧的上一帧没有意义）
    if (dt > 1e-3 && dt < 1.0) {
      const double limit = velocity_clip_;
      const double measured_x =
        std::max(-limit, std::min(limit, (cx - prev.cx) / dt));
      const double measured_y =
        std::max(-limit, std::min(limit, (cy - prev.cy) / dt));
      const double a = velocity_alpha_;
      vx = prev.vx + a * (measured_x - prev.vx);
      vy = prev.vy + a * (measured_y - prev.vy);
    }
  }
  Motion m;
  m.stamp = stamp_s;
  m.cx = cx;
  m.cy = cy;
  m.vx = vx;
  m.vy = vy;
  motion_[track_id] = m;
}

void ByteTrackerNode::feed_empty()
{
  // 关键：空帧也要喂给跟踪器，否则轨迹永远不老死，
  // 人走了再回来会被匹配到同一条旧轨迹（时间跨度几十秒，
  // 卡尔曼状态早已外推到离谱的位置）。
  static const std::vector<std::array<double, 6>> kEmpty;
  tracker_->update(kEmpty);
}

void ByteTrackerNode::on_detections(
  const cerberus_msgs::msg::DetectionArray & msg)
{
  frames_++;
  const double stamp_s = stamp_seconds(msg.header.stamp);

  cerberus_msgs::msg::DetectionArray output;
  output.header = msg.header;

  if (msg.detections.empty()) {
    empty_frames_++;
    feed_empty();
    if (frames_ % 30 == 0) {
      RCLCPP_DEBUG(
        get_logger(), "byte_tracker: 累计 %ld 帧无检测，轨迹已空",
        empty_frames_);
    }
    pub_->publish(output);
    return;
  }

  empty_frames_ = 0;

  std::vector<std::array<double, 6>> dets;
  dets.reserve(msg.detections.size());
  for (const auto & d : msg.detections) {
    dets.push_back({d.x_min, d.y_min, d.x_max, d.y_max,
      static_cast<double>(d.confidence), static_cast<double>(d.class_id)});
  }

  const std::vector<STrack> tracks = tracker_->update(dets);

  // 关联回输入框：ByteTrack 返回的是【卡尔曼平滑后】的框，顺序和数量
  // 都不保证与输入一致（未激活的低分框不会出现在输出里），
  // 所以用 IoU 反查，而不是按下标硬对应。
  std::vector<std::array<double, 4>> det_boxes, track_boxes;
  det_boxes.reserve(dets.size());
  for (const auto & d : dets) {
    det_boxes.push_back({d[0], d[1], d[2], d[3]});
  }
  track_boxes.reserve(tracks.size());
  for (const auto & t : tracks) {
    track_boxes.push_back(t.current_tlbr());
  }
  const std::vector<double> overlaps = box_iou_batch(det_boxes, track_boxes);

  int assigned = 0;
  std::set<int> activated;
  output.detections.reserve(msg.detections.size());

  for (size_t i = 0; i < msg.detections.size(); ++i) {
    const auto & src = msg.detections[i];
    cerberus_msgs::msg::Detection item;
    item.class_id = src.class_id;
    item.class_name = src.class_name;
    item.confidence = src.confidence;
    item.x_min = src.x_min;
    item.y_min = src.y_min;
    item.x_max = src.x_max;
    item.y_max = src.y_max;
    item.track_id = 0;
    item.vx_px = 0.0f;
    item.vy_px = 0.0f;

    if (!tracks.empty()) {
      // argmax 取最大 IoU 的轨迹
      size_t best = 0;
      double best_iou = overlaps[i * tracks.size()];
      for (size_t j = 1; j < tracks.size(); ++j) {
        const double v = overlaps[i * tracks.size() + j];
        if (v > best_iou) {
          best_iou = v;
          best = j;
        }
      }
      if (best_iou >= match_iou_ && tracks[best].external_track_id > 0) {
        const int track_id = tracks[best].external_track_id;
        const auto box = track_boxes[best];
        double vx = 0.0, vy = 0.0;
        update_motion(
          track_id, stamp_s, 0.5 * (box[0] + box[2]),
          0.5 * (box[1] + box[3]), vx, vy);
        item.track_id = static_cast<uint32_t>(track_id);
        item.vx_px = static_cast<float>(vx);
        item.vy_px = static_cast<float>(vy);
        activated.insert(track_id);
        assigned++;
      }
    }
    output.detections.push_back(item);
  }

  // 清掉已经死掉的轨迹的运动缓存（不在本轮激活集合里且超过 2s 没更新）
  for (auto it = motion_.begin(); it != motion_.end(); ) {
    if (!activated.count(it->first) && stamp_s - it->second.stamp > 2.0) {
      it = motion_.erase(it);
    } else {
      ++it;
    }
  }

  pub_->publish(output);

  if (frames_ % 60 == 0) {
    RCLCPP_INFO(
      get_logger(), "byte_tracker: %zu 检测 / %d 已关联 / %zu 条轨迹",
      msg.detections.size(), assigned, motion_.size());
  }
}

}  // namespace cerberus_vision