// 目标选择与 EMA 平滑。1:1 移植自 follow_person.py 的 _pick / _on_detections。
#include "cerberus_follow_cpp/target_tracker.hpp"

#include <cmath>

namespace cerberus_follow_cpp
{
void TargetPicker::reset()
{
  has_prev_u_ = false;
  prev_u_ = 0.0;
  locked_track_id_ = 0;
  pending_switch_ = 0;
  target_ = TargetState();
}

uint32_t TargetPicker::take_track_switch()
{
  const uint32_t v = pending_switch_;
  pending_switch_ = 0;
  return v;
}

const Candidate * TargetPicker::pick(
  const Candidate * items, int count, double cx)
{
  if (items == nullptr || count <= 0) {
    return nullptr;
  }
  const double cx_safe = std::max(cx, 1.0);
  const Candidate * best = nullptr;
  double best_score = -1e9;

  for (int k = 0; k < count; ++k) {
    const Candidate & det = items[k];
    const double u = det.box.center_u();
    // 居中程度：0（贴边）/ 1（正中）
    const double center = 1.0 - std::min(1.0, std::fabs(u - cx) / cx_safe);
    double score = det.confidence * (0.5 + 0.5 * center);
    if (det.track_id != 0 && det.track_id == locked_track_id_) {
      // 锁定有效：给一个远大于其他项的加成，只要这个 ID 还在视野里，
      // 就不会被另一个更靠近画面中心的人抢走。
      score += 1.0;
    } else if (has_prev_u_) {
      // 横坐标差小于画面 1/4 宽 -> 认为还是同一个人
      if (std::fabs(u - prev_u_) < 0.25 * cx_safe) {
        score += 0.25;
      }
    }
    if (score > best_score) {
      best = &items[k];
      best_score = score;
    }
  }

  if (best != nullptr) {
    prev_u_ = best->box.center_u();
    has_prev_u_ = true;
    if (best->track_id != 0) {
      if (best->track_id != locked_track_id_) {
        pending_switch_ = best->track_id;
      }
      locked_track_id_ = best->track_id;
    }
    // 本帧没有任何带 ID 的框（跟丢或跟踪节点没起）时保持锁定不变，
    // 等 ID 回来 —— 否则一旦退回无 ID 检测就再也锁不上。
  }
  return best;
}

void TargetPicker::update(
  const Measurement & m, double map_x, double map_y, double now)
{
  const bool has_map = std::isfinite(map_x) && std::isfinite(map_y);
  const double mx = has_map ? map_x : 0.0;
  const double my = has_map ? map_y : 0.0;

  target_.raw_dist = m.dist;
  target_.raw_bearing = m.bearing;

  if (!target_.valid) {
    target_.valid = true;
    target_.dist = m.dist;
    target_.bearing = m.bearing;
    target_.map_x = mx;
    target_.map_y = my;
    target_.stamp = now;
    return;
  }
  const double k = ema_alpha_;
  target_.dist += k * (m.dist - target_.dist);
  target_.bearing += k * (m.bearing - target_.bearing);
  // 局部模式下 map 坐标恒为 0，不能参与平滑，否则一旦哪天切到 Nav2
  // 会从一个 0,0 开始慢慢爬过来。只在有 map 值时更新。
  if (has_map) {
    target_.map_x += k * (mx - target_.map_x);
    target_.map_y += k * (my - target_.map_y);
  }
  target_.stamp = now;
}

}  // namespace cerberus_follow_cpp