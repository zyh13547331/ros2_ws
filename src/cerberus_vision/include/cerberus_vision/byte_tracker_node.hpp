// ByteTrack 跟踪节点：给 vision_node 的检测框分配稳定的 track_id。
//
// 职责边界（只做一件事）：
//   - 不做检测（cerberus_vision/vision_node 做）
//   - 不做 3D 投影 / 避障（semantic_projection_node、Nav2 做）
//   - 只做：检测框 <-> 轨迹的关联，输出带 track_id 的同一份检测
//
// 数据流：
//   /cerberus/detections  (无 track_id)
//         -> 本节点 -> /cerberus/tracks (同一 DetectionArray，多了 track_id/vx_px/vy_px)
//
// 从 scripts/byte_tracker_node.py 移植（2026-11）。原来依赖 pip 包
// supervision：一个 274 行的节点为此付出每帧 numpy 向量化 + GIL 的代价，
// 实测空转 6.9% CPU。关联算法本体已在本包里独立实现并做过 60 帧逐帧
// track_id 对拍，与原实现完全一致。
#pragma once

#include <map>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <cerberus_msgs/msg/detection_array.hpp>

#include "cerberus_vision/byte_track.hpp"

namespace cerberus_vision
{
class ByteTrackerNode : public rclcpp::Node
{
public:
  explicit ByteTrackerNode(const rclcpp::NodeOptions & options);

private:
  void on_detections(const cerberus_msgs::msg::DetectionArray & msg);
  void feed_empty();

  // 像素速度：框中心差分 + 一阶低通。track_id 变了就是新目标，重新起算。
  void update_motion(
    int track_id, double stamp_s, double cx, double cy,
    double & vx, double & vy);

  std::string detections_topic_;
  std::string tracks_topic_;

  double match_iou_ = 0.20;
  double velocity_alpha_ = 0.50;
  double velocity_clip_ = 4000.0;

  std::unique_ptr<ByteTrack> tracker_;

  struct Motion
  {
    double stamp = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    double vx = 0.0;
    double vy = 0.0;
  };
  // track_id -> 最近一次的位置与速度
  std::map<int, Motion> motion_;

  long frames_ = 0;
  long empty_frames_ = 0;

  rclcpp::Subscription<cerberus_msgs::msg::DetectionArray>::SharedPtr sub_;
  rclcpp::Publisher<cerberus_msgs::msg::DetectionArray>::SharedPtr pub_;
};

}  // namespace cerberus_vision