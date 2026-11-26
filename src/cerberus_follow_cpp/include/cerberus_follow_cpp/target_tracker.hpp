// 多目标里挑一个主目标，并维护跟随目标的平滑状态。
//
// 对应 Python 的 _pick + target/target_raw 那段。拆出来的理由：
// 打分逻辑与 ROS 无关，但很容易调（置信度权重、居中权重、ID 锁定期），
// 单独一个类才好写测试和按需替换策略。
#pragma once

#include <cstdint>

#include "cerberus_follow_cpp/depth_frame.hpp"
#include "cerberus_follow_cpp/project.hpp"

namespace cerberus_follow_cpp
{
// 一个候选检测（已按 class/confidence 过滤过）。
struct Candidate
{
  BoxPx box;
  double confidence = 0.0;
  uint32_t track_id = 0;
};

// 平滑后的目标状态。
struct TargetState
{
  bool valid = false;
  double dist = 0.0;
  double bearing = 0.0;
  double map_x = 0.0;
  double map_y = 0.0;
  double stamp = 0.0;      // 单调时刻（秒）
  double raw_dist = 0.0;   // 未平滑值，仅用于日志对照
  double raw_bearing = 0.0;
};

// 目标选择 + 平滑。
//
// 打分 = 置信度 × 居中程度，再加两类连续性奖励：
//   - 有 track_id 时：同一个 ID 直接加权（最强、最可靠）；
//   - 没有 track_id 时：与上一帧横坐标接近（退化的连续性判断）。
// 多人交叉时位置判据会直接跳人，ID 判据不会 —— 车突然转向另一个人，
// 比跟丢还危险。
class TargetPicker
{
public:
  void configure(double ema_alpha) {ema_alpha_ = ema_alpha;}

  // 重置全部状态（切模式时用）。
  void reset();

  // 从候选里挑一个。返回 nullptr 表示本帧没有合适目标。
  const Candidate * pick(const Candidate * items, int count, double cx);

  uint32_t locked_track_id() const {return locked_track_id_;}
  // 目标选择时是否真的换了锁定 ID（调用方据此打日志，避免刷屏）。
  uint32_t take_track_switch();

  // 用一次测量更新平滑状态。map 坐标只在 use_nav2 时有意义，传 NaN 表示不用。
  void update(const Measurement & m, double map_x, double map_y, double now);

  const TargetState & target() const {return target_;}
  bool has_target() const {return target_.valid;}
  void clear_target() {target_ = TargetState();}

private:
  double ema_alpha_ = 0.35;
  bool has_prev_u_ = false;
  double prev_u_ = 0.0;
  uint32_t locked_track_id_ = 0;
  uint32_t pending_switch_ = 0;
  TargetState target_;
};

}  // namespace cerberus_follow_cpp