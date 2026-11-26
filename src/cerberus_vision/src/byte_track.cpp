// ByteTrack 跟踪核心实现。1:1 对应 supervision 0.22.0。
//
// 实现要点：Python 版全程用对象引用（pool / unconfirmed / r_tracked 都是
// 同一批 STrack 的别名），就地 update/predict 会直接改到容器里的对象。
// C++ 侧必须用指针表达同一语义，否则按值拷贝会让卡尔曼状态更新丢失，
// 表现为「轨迹一直不收敛、ID 每帧都在换」。
#include "cerberus_vision/byte_track.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace cerberus_vision
{
// ---------------------------------------------------------------- STrack

std::array<double, 4> STrack::current_tlwh() const
{
  // 与 supervision 的 tlwh property 一致：只要有过卡尔曼状态，就一律用
  // 平滑后的值。早期版本在这里退回 tlwh 原始观测，结果 update() 之后框
  // 仍停留在旧位置（均值动了、框没动），表现为跟踪框滞后一帧且永不自愈。
  if (!has_mean) {
    return tlwh;
  }
  std::array<double, 4> ret{mean[0], mean[1], mean[2] * mean[3], mean[3]};
  ret[0] -= ret[2] / 2.0;
  ret[1] -= ret[3] / 2.0;
  return ret;
}

std::array<double, 4> STrack::current_tlbr() const
{
  std::array<double, 4> ret = current_tlwh();
  ret[2] += ret[0];
  ret[3] += ret[1];
  return ret;
}

void STrack::predict()
{
  Vec8 mean_state = mean;
  if (state != TrackState::Tracked) {
    // 未确认/丢失的轨迹不往后外推高度速度，避免越推越离谱
    mean_state[7] = 0.0;
  }
  Vec8 out_mean{};
  Mat8 out_cov{};
  kf_.predict(mean_state, covariance, out_mean, out_cov);
  mean = out_mean;
  covariance = out_cov;
  has_mean = true;
}

void STrack::activate(int frame)
{
  const std::array<double, 4> xyah = tlwh_to_xyah(tlwh);
  kf_.initiate(xyah, mean, covariance);
  has_mean = true;
  tracklet_len = 0;
  state = TrackState::Tracked;
  if (frame == 1) {
    is_activated = true;
  }
  frame_id = frame;
  start_frame = frame;
}

void STrack::re_activate(const STrack & new_track, int frame, bool new_id)
{
  const std::array<double, 4> xyah = tlwh_to_xyah(new_track.tlwh);
  Vec8 out_mean{};
  Mat8 out_cov{};
  kf_.update(mean, covariance, xyah, out_mean, out_cov);
  mean = out_mean;
  covariance = out_cov;
  has_mean = true;
  tracklet_len = 0;
  state = TrackState::Tracked;
  frame_id = frame;
  if (new_id) {
    internal_track_id = ++*id_counter_;
  }
  score = new_track.score;
  class_id = new_track.class_id;
}

void STrack::apply_update(const STrack & new_track, int frame)
{
  const std::array<double, 4> xyah = tlwh_to_xyah(new_track.tlwh);
  Vec8 out_mean{};
  Mat8 out_cov{};
  kf_.update(mean, covariance, xyah, out_mean, out_cov);
  mean = out_mean;
  covariance = out_cov;
  has_mean = true;

  frame_id = frame;
  tracklet_len += 1;
  state = TrackState::Tracked;
  if (tracklet_len == min_consecutive_frames_) {
    is_activated = true;
    if (external_track_id == -1) {
      external_track_id = ++*external_counter_;
    }
  }
  score = new_track.score;
  class_id = new_track.class_id;
}

std::array<double, 4> STrack::tlbr_to_tlwh(const std::array<double, 4> & b)
{
  return {b[0], b[1], b[2] - b[0], b[3] - b[1]};
}

std::array<double, 4> STrack::tlwh_to_tlbr(const std::array<double, 4> & b)
{
  return {b[0], b[1], b[2] + b[0], b[3] + b[1]};
}

std::array<double, 4> STrack::tlwh_to_xyah(const std::array<double, 4> & b)
{
  std::array<double, 4> ret = b;
  ret[0] += ret[2] / 2.0;
  ret[1] += ret[3] / 2.0;
  ret[2] /= ret[3];
  return ret;
}

// ---------------------------------------------------------------- 几何/指派

std::vector<double> box_iou_batch(
  const std::vector<std::array<double, 4>> & a,
  const std::vector<std::array<double, 4>> & b)
{
  std::vector<double> out(a.size() * b.size(), 0.0);
  for (size_t i = 0; i < a.size(); ++i) {
    const double area_a =
      std::max(0.0, a[i][2] - a[i][0]) * std::max(0.0, a[i][3] - a[i][1]);
    for (size_t j = 0; j < b.size(); ++j) {
      const double area_b =
        std::max(0.0, b[j][2] - b[j][0]) * std::max(0.0, b[j][3] - b[j][1]);
      const double x1 = std::max(a[i][0], b[j][0]);
      const double y1 = std::max(a[i][1], b[j][1]);
      const double x2 = std::min(a[i][2], b[j][2]);
      const double y2 = std::min(a[i][3], b[j][3]);
      const double inter = std::max(0.0, x2 - x1) * std::max(0.0, y2 - y1);
      const double uni = area_a + area_b - inter;
      // np.nan_to_num：并集为 0（两个退化框）时按 0 处理
      out[i * b.size() + j] = uni > 0.0 ? inter / uni : 0.0;
    }
  }
  return out;
}

std::vector<std::pair<int, int>> linear_sum_assignment(
  const std::vector<std::vector<double>> & cost)
{
  // 匈牙利算法 O(n^3)。规模只有几十条轨迹，不需要更复杂的 JV 版本。
  // 行数 > 列数时转置求解，与 scipy 的行列语义保持一致。
  const int n_in = static_cast<int>(cost.size());
  if (n_in == 0) {
    return {};
  }
  const int m_in = static_cast<int>(cost[0].size());
  if (m_in == 0) {
    return {};
  }
  const bool transposed = n_in > m_in;
  const int n = transposed ? m_in : n_in;
  const int m = transposed ? n_in : m_in;

  auto at = [&](int i, int j) {return transposed ? cost[j][i] : cost[i][j];};

  constexpr double kInfCost = 1e18;
  std::vector<double> u(n + 1, 0.0), v(m + 1, 0.0);
  std::vector<int> p(m + 1, 0), way(m + 1, 0);
  for (int i = 1; i <= n; ++i) {
    p[0] = i;
    int j0 = 0;
    std::vector<double> minv(m + 1, kInfCost);
    std::vector<char> used(m + 1, false);
    do {
      used[j0] = true;
      const int i0 = p[j0];
      double delta = kInfCost;
      int j1 = 0;
      for (int j = 1; j <= m; ++j) {
        if (!used[j]) {
          const double cur = at(i0 - 1, j - 1) - u[i0] - v[j];
          if (cur < minv[j]) {
            minv[j] = cur;
            way[j] = j0;
          }
          if (minv[j] < delta) {
            delta = minv[j];
            j1 = j;
          }
        }
      }
      for (int j = 0; j <= m; ++j) {
        if (used[j]) {
          u[p[j]] += delta;
          v[j] -= delta;
        } else {
          minv[j] -= delta;
        }
      }
      j0 = j1;
    } while (p[j0] != 0);
    do {
      const int j1 = way[j0];
      p[j0] = p[j1];
      j0 = j1;
    } while (j0 != 0);
  }

  std::vector<std::pair<int, int>> result;
  for (int j = 1; j <= m; ++j) {
    if (p[j] != 0) {
      const int row = p[j] - 1;
      const int col = j - 1;
      result.emplace_back(transposed ? col : row, transposed ? row : col);
    }
  }
  std::sort(result.begin(), result.end());
  return result;
}

namespace
{
// 代价矩阵。必须显式带 rows/cols：Python 里 np.zeros((0, 3)) 仍然「知道」
// 有 3 列，linear_assignment 会把 3 个下标全部判为未匹配；用裸
// vector<vector<double>> 时空矩阵会丢掉列数，导致所有检测被静默丢弃。
struct CostMatrix
{
  size_t rows = 0;
  size_t cols = 0;
  std::vector<std::vector<double>> v;
};

inline std::array<double, 4> box_of(const STrack & t)
{
  return t.current_tlbr();
}
inline std::array<double, 4> box_of(const STrack * t)
{
  return t->current_tlbr();
}

template<typename TA, typename TB>
CostMatrix iou_distance_impl(const TA & a, const TB & b)
{
  CostMatrix out;
  out.rows = a.size();
  out.cols = b.size();
  out.v.assign(out.rows, std::vector<double>(out.cols, 0.0));
  if (out.rows == 0 || out.cols == 0) {
    return out;
  }
  std::vector<std::array<double, 4>> al, bl;
  al.reserve(out.rows);
  bl.reserve(out.cols);
  for (const auto & t : a) {
    al.push_back(box_of(t));
  }
  for (const auto & t : b) {
    bl.push_back(box_of(t));
  }
  const std::vector<double> ious = box_iou_batch(al, bl);
  for (size_t i = 0; i < out.rows; ++i) {
    for (size_t j = 0; j < out.cols; ++j) {
      out.v[i][j] = 1.0 - ious[i * out.cols + j];
    }
  }
  return out;
}

// 轨迹指针 x 轨迹指针
CostMatrix iou_distance(
  const std::vector<STrack *> & a, const std::vector<STrack *> & b)
{
  return iou_distance_impl(a, b);
}

// 轨迹指针 x 检测值
CostMatrix iou_distance(
  const std::vector<STrack *> & a, const std::vector<STrack> & b)
{
  return iou_distance_impl(a, b);
}

// 轨迹值 x 轨迹值（去重判定用）
CostMatrix iou_distance(
  const std::vector<STrack> & a, const std::vector<STrack> & b)
{
  return iou_distance_impl(a, b);
}

// fuse_score：把检测置信度乘进相似度，低分框更难抢到轨迹
void fuse_score(CostMatrix & cm, const std::vector<STrack> & dets)
{
  if (cm.rows == 0 || cm.cols == 0) {
    return;
  }
  for (size_t i = 0; i < cm.rows; ++i) {
    for (size_t j = 0; j < cm.cols; ++j) {
      const double iou_sim = 1.0 - cm.v[i][j];
      cm.v[i][j] = 1.0 - iou_sim * dets[j].score;
    }
  }
}

struct Assignment
{
  std::vector<std::pair<int, int>> matches;
  std::vector<int> unmatched_a;
  std::vector<int> unmatched_b;
};

// supervision 的 linear_assignment：代价超过阈值的对直接判为未匹配
Assignment assign_with_thresh(CostMatrix cm, double thresh)
{
  Assignment out;
  if (cm.rows == 0 || cm.cols == 0) {
    for (size_t i = 0; i < cm.rows; ++i) {
      out.unmatched_a.push_back(static_cast<int>(i));
    }
    for (size_t j = 0; j < cm.cols; ++j) {
      out.unmatched_b.push_back(static_cast<int>(j));
    }
    return out;
  }
  // 先把超过阈值的代价抬到 thresh+1e-4，再解指派，最后把仍超过阈值的对剔除。
  // 这样既保证指派最优，又不会被烂匹配污染。
  for (auto & row : cm.v) {
    for (auto & val : row) {
      if (val > thresh) {
        val = thresh + 1e-4;
      }
    }
  }
  const auto assign = linear_sum_assignment(cm.v);
  std::vector<char> row_matched(cm.rows, false), col_matched(cm.cols, false);
  for (const auto & pr : assign) {
    if (cm.v[pr.first][pr.second] <= thresh) {
      out.matches.emplace_back(pr.first, pr.second);
      row_matched[pr.first] = true;
      col_matched[pr.second] = true;
    }
  }
  for (size_t i = 0; i < cm.rows; ++i) {
    if (!row_matched[i]) {
      out.unmatched_a.push_back(static_cast<int>(i));
    }
  }
  for (size_t j = 0; j < cm.cols; ++j) {
    if (!col_matched[j]) {
      out.unmatched_b.push_back(static_cast<int>(j));
    }
  }
  return out;
}
}  // namespace

// ---------------------------------------------------------------- ByteTrack

ByteTrack::ByteTrack(
  double track_activation_threshold, int lost_track_buffer,
  double minimum_matching_threshold, double frame_rate,
  int minimum_consecutive_frames)
: track_activation_threshold_(track_activation_threshold),
  minimum_matching_threshold_(minimum_matching_threshold),
  // det_thresh = 激活阈值 + 0.1：新轨迹必须比「参与第一轮关联」更高分，
  // 否则低分虚检会不停建新轨迹
  det_thresh_(track_activation_threshold + 0.1),
  max_time_lost_(static_cast<int>(frame_rate / 30.0 * lost_track_buffer)),
  minimum_consecutive_frames_(minimum_consecutive_frames)
{
}

void ByteTrack::reset()
{
  frame_id_ = 0;
  tracked_tracks_.clear();
  lost_tracks_.clear();
  removed_tracks_.clear();
  next_id_ = 0;
  next_external_id_ = 0;
}

void ByteTrack::bind(STrack & t)
{
  t.set_counters(&next_id_, &next_external_id_, minimum_consecutive_frames_);
}

std::vector<STrack> ByteTrack::update(const std::vector<std::array<double, 6>> & dets)
{
  frame_id_ += 1;
  std::vector<STrack> activated;
  std::vector<STrack> refind;
  std::vector<STrack> lost_now;
  std::vector<STrack> removed_now;

  // 按置信度切成两批：高的进第一轮，低的（>0.1 且 <= 阈值）进第二轮。
  // 这就是 ByteTrack 抗遮挡的关键——低分框也能救回已丢失的轨迹。
  std::vector<STrack> det_first;
  std::vector<STrack> det_second;
  for (const auto & d : dets) {
    STrack t;
    t.tlwh = STrack::tlbr_to_tlwh({d[0], d[1], d[2], d[3]});
    t.score = d[4];
    t.class_id = d[5];
    if (d[4] > track_activation_threshold_) {
      det_first.push_back(t);
    } else if (d[4] > 0.1) {
      det_second.push_back(t);
    }
  }
  for (auto & t : det_first) {
    bind(t);
  }
  for (auto & t : det_second) {
    bind(t);
  }

  // 未确认的轨迹单独放一边（未激活 = 还没攒够帧数）
  std::vector<STrack *> unconfirmed;
  std::vector<STrack *> tracked;
  for (auto & t : tracked_tracks_) {
    if (!t.is_activated) {
      unconfirmed.push_back(&t);
    } else {
      tracked.push_back(&t);
    }
  }

  // 第一轮：已确认轨迹 + 丢失轨迹 对 高分框
  std::vector<STrack *> pool = tracked;
  {
    std::set<int> seen;
    for (const auto * t : pool) {
      seen.insert(t->internal_track_id);
    }
    for (auto & t : lost_tracks_) {
      if (seen.insert(t.internal_track_id).second) {
        pool.push_back(&t);
      }
    }
  }
  for (auto * t : pool) {
    t->predict();
  }

  CostMatrix cost = iou_distance(pool, det_first);
  fuse_score(cost, det_first);
  const Assignment a1 = assign_with_thresh(cost, minimum_matching_threshold_);
  for (const auto & pr : a1.matches) {
    STrack * track = pool[pr.first];
    const STrack & det = det_first[pr.second];
    if (track->state == TrackState::Tracked) {
      track->apply_update(det, frame_id_);
      activated.push_back(*track);
    } else {
      track->re_activate(det, frame_id_, false);
      refind.push_back(*track);
    }
  }

  // 第二轮：上一轮没匹配上的「仍在跟踪」轨迹 对 低分框
  std::vector<STrack *> r_tracked;
  for (int idx : a1.unmatched_a) {
    if (pool[idx]->state == TrackState::Tracked) {
      r_tracked.push_back(pool[idx]);
    }
  }
    // 注意：这一轮【不】做 fuse_score。低分框本来就是用来救场的，
    // 再乘置信度会把它们全压死（supervision 原文这里也只有 iou_distance）。
  CostMatrix cost2 = iou_distance(r_tracked, det_second);
  const Assignment a2 = assign_with_thresh(cost2, 0.5);
  for (const auto & pr : a2.matches) {
    STrack * track = r_tracked[pr.first];
    const STrack & det = det_second[pr.second];
    if (track->state == TrackState::Tracked) {
      track->apply_update(det, frame_id_);
      activated.push_back(*track);
    } else {
      track->re_activate(det, frame_id_, false);
      refind.push_back(*track);
    }
  }
  // 两轮都没救回来的跟踪中轨迹 -> 丢失
  for (int idx : a2.unmatched_a) {
    STrack * t = r_tracked[idx];
    if (t->state != TrackState::Lost) {
      t->state = TrackState::Lost;
      lost_now.push_back(*t);
    }
  }

  // 未确认轨迹对剩下没被占用的高分框
  std::vector<STrack> det_rest;
  for (int idx : a1.unmatched_b) {
    det_rest.push_back(det_first[idx]);
  }
  CostMatrix cost3 = iou_distance(unconfirmed, det_rest);
  fuse_score(cost3, det_rest);
  const Assignment a3 = assign_with_thresh(cost3, 0.7);
  for (const auto & pr : a3.matches) {
    unconfirmed[pr.first]->apply_update(det_rest[pr.second], frame_id_);
    activated.push_back(*unconfirmed[pr.first]);
  }
  for (int idx : a3.unmatched_a) {
    unconfirmed[idx]->state = TrackState::Removed;
    removed_now.push_back(*unconfirmed[idx]);
  }

  // 剩下的高分框 -> 新建轨迹（要求分数过 det_thresh_）
  for (int idx : a3.unmatched_b) {
    STrack t = det_rest[idx];
    if (t.score < det_thresh_) {
      continue;
    }
    t.internal_track_id = ++next_id_;
    t.activate(frame_id_);
      // external_track_id 在 activate 时就分配（对应 supervision 的
      // activate 里那段），但【本帧不置 is_activated】——只有 frame_id==1
      // 那条路径会立刻激活。否则每帧都会冒出一个还没经过关联验证的
      // 「幽灵轨迹」，输出条数与真值对不上。
    if (minimum_consecutive_frames_ == 1) {
      t.external_track_id = ++next_external_id_;
    }
    activated.push_back(t);
  }

  // 丢失太久的轨迹 -> 删除
  for (auto & t : lost_tracks_) {
    if (frame_id_ - t.end_frame() > max_time_lost_) {
      t.state = TrackState::Removed;
      removed_now.push_back(t);
    }
  }

  // ---- 收尾：合并、去重（对应 supervision 的 joint/sub/remove_duplicate）----
    //
    // 按 internal_track_id 合并时必须以 activated/refind 里的最新实例为准。
    // joint_tracks 在 Python 里是「先 a 后 b，重复的跳过」，即 a 优先；
    // 而 a 里的元素是【旧状态的拷贝】。所以这里反过来做：先放新实例
    // （activated/refind），再用旧的补位。否则卡尔曼更新过的新状态会被
    // 上一帧的旧状态覆盖，表现是框一直滞后、ID 不停新建。
  std::vector<STrack> new_tracked;
  for (const auto & t : tracked_tracks_) {
    if (t.state == TrackState::Tracked) {
      new_tracked.push_back(t);
    }
  }
    auto joint_append = [](std::vector<STrack> & base, const std::vector<STrack> & add) {
      std::set<int> seen;
      for (const auto & t : base) {
        seen.insert(t.internal_track_id);
      }
      for (const auto & t : add) {
        if (seen.insert(t.internal_track_id).second) {
            base.push_back(t);
        }
      }
    };
  auto subtract = [](const std::vector<STrack> & base, const std::vector<STrack> & rm) {
      std::set<int> ids;
      for (const auto & t : rm) {
        ids.insert(t.internal_track_id);
      }
      std::vector<STrack> out;
      for (const auto & t : base) {
        if (!ids.count(t.internal_track_id)) {
          out.push_back(t);
        }
      }
      return out;
    };

    // 新实例优先：activated / refind 是这一帧真正更新过的轨迹
    std::vector<STrack> merged = activated;
    joint_append(merged, refind);
    std::vector<STrack> old_tracked;
    for (const auto & t : tracked_tracks_) {
      if (t.state == TrackState::Tracked) {
        old_tracked.push_back(t);
      }
    }
    joint_append(merged, old_tracked);
    new_tracked.swap(merged);

  std::vector<STrack> new_lost = subtract(lost_tracks_, new_tracked);
  for (const auto & t : lost_now) {
    new_lost.push_back(t);
  }
  new_lost = subtract(new_lost, removed_tracks_);
  removed_tracks_ = removed_now;

  // 同一条轨迹同时出现在 tracked 和 lost 里时，按存活时间长的一方保留
  {
    std::vector<STrack *> a, b;
    a.reserve(new_tracked.size());
    b.reserve(new_lost.size());
    for (auto & t : new_tracked) {
      a.push_back(&t);
    }
    for (auto & t : new_lost) {
      b.push_back(&t);
    }
    const CostMatrix d = iou_distance(a, b);
    std::set<size_t> dup_a, dup_b;
        for (size_t i = 0; i < d.rows; ++i) {
          for (size_t j = 0; j < d.cols; ++j) {
            if (d.v[i][j] < 0.15) {
          const int time_a = new_tracked[i].frame_id - new_tracked[i].start_frame;
          const int time_b = new_lost[j].frame_id - new_lost[j].start_frame;
          if (time_a > time_b) {
            dup_b.insert(j);
          } else {
            dup_a.insert(i);
          }
        }
      }
    }
    std::vector<STrack> fa, fb;
    for (size_t i = 0; i < new_tracked.size(); ++i) {
      if (!dup_a.count(i)) {
        fa.push_back(new_tracked[i]);
      }
    }
    for (size_t j = 0; j < new_lost.size(); ++j) {
      if (!dup_b.count(j)) {
        fb.push_back(new_lost[j]);
      }
    }
    new_tracked.swap(fa);
    new_lost.swap(fb);
  }

  tracked_tracks_.swap(new_tracked);
  lost_tracks_.swap(new_lost);

  std::vector<STrack> output;
  for (const auto & t : tracked_tracks_) {
    if (t.is_activated) {
      output.push_back(t);
    }
  }
  return output;
}

}  // namespace cerberus_vision