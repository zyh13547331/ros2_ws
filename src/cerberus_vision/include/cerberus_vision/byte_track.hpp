// ByteTrack 跟踪核心。1:1 对应 supervision 0.22.0 的 STrack/BaseTrack +
// update_with_tensors。单独成文件，便于脱离 ROS 单测关联逻辑。
#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "cerberus_vision/kalman_filter.hpp"

namespace cerberus_vision
{
enum class TrackState
{
  New = 0,
  Tracked = 1,
  Lost = 2,
  Removed = 3,
};

// 一条轨迹。字段与 supervision 的 STrack 一一对应，名字保留其语义
// （internal_track_id 用于内部去重，external_track_id 是给外部看的编号）。
struct STrack
{
  std::array<double, 4> tlwh{{0.0, 0.0, 0.0, 0.0}};   // x, y, w, h
  double score = 0.0;
  double class_id = 0.0;

  bool is_activated = false;
  TrackState state = TrackState::New;

  int internal_track_id = 0;
  int external_track_id = -1;

  Vec8 mean{};
  Mat8 covariance{};
  bool has_mean = false;

  int tracklet_len = 0;
  int frame_id = 0;
  int start_frame = 0;

  // 编号由持有它的 ByteTrack 统一分配，这里只借用计数器
  int * id_counter_ = nullptr;
  int * external_counter_ = nullptr;
  int min_consecutive_frames_ = 1;

  int end_frame() const {return frame_id;}

  void set_counters(int * id_counter, int * external_counter, int min_consecutive)
  {
    id_counter_ = id_counter;
    external_counter_ = external_counter;
    min_consecutive_frames_ = min_consecutive;
  }

  // 当前框（tlwh）。有卡尔曼状态时用平滑后的，否则用原始观测。
  std::array<double, 4> current_tlwh() const;
  // 当前框（tlbr）。
  std::array<double, 4> current_tlbr() const;

  void predict();
  void activate(int frame);
  void re_activate(const STrack & new_track, int frame, bool new_id);
  void apply_update(const STrack & new_track, int frame);

  static std::array<double, 4> tlbr_to_tlwh(const std::array<double, 4> & b);
  static std::array<double, 4> tlwh_to_tlbr(const std::array<double, 4> & b);
  static std::array<double, 4> tlwh_to_xyah(const std::array<double, 4> & b);

  KalmanFilter kf_;
};

// ByteTrack。参数语义见 supervision 文档：track_activation_threshold 是第一轮
// 的置信度门槛，lost_track_buffer 决定轨迹老死前能丢多少帧，
// minimum_matching_threshold 是第一轮关联允许的最大 IoU 代价（1-IoU）。
class ByteTrack
{
public:
  ByteTrack(
    double track_activation_threshold, int lost_track_buffer,
    double minimum_matching_threshold, double frame_rate,
    int minimum_consecutive_frames = 1);

  // 输入：每帧的 (x_min, y_min, x_max, y_max, confidence, class_id)。
  // 输出：已激活的轨迹。
  std::vector<STrack> update(const std::vector<std::array<double, 6>> & dets);

  // 清空全部状态并重置编号（空输入异常时的兜底）。
  void reset();

private:
  void bind(STrack & t);

  double track_activation_threshold_;
  double minimum_matching_threshold_;
  double det_thresh_;
  int max_time_lost_;
  int minimum_consecutive_frames_;
  int frame_id_ = 0;

  std::vector<STrack> tracked_tracks_;
  std::vector<STrack> lost_tracks_;
  std::vector<STrack> removed_tracks_;

  int next_id_ = 0;
  int next_external_id_ = 0;
};

// 成对 IoU。(N,4)x(M,4) -> N*M 行主序。
std::vector<double> box_iou_batch(
  const std::vector<std::array<double, 4>> & a,
  const std::vector<std::array<double, 4>> & b);

// 匈牙利指派（等价 scipy.optimize.linear_sum_assignment），返回 (行, 列) 对。
std::vector<std::pair<int, int>> linear_sum_assignment(
  const std::vector<std::vector<double>> & cost);

}  // namespace cerberus_vision