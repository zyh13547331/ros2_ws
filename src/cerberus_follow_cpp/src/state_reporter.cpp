// 状态字与统计。1:1 移植自 follow_person.py 的 _set_state /
// _blocked_state / _publish_status 里的统计部分。
#include "cerberus_follow_cpp/state_reporter.hpp"

#include <cstring>

namespace cerberus_follow_cpp
{
const char * to_string(FollowState s)
{
  switch (s) {
    case FollowState::Idle: return "idle";
    case FollowState::NoCamera: return "no_camera";
    case FollowState::Searching: return "searching";
    case FollowState::SearchingPerson: return "searching_person";
    case FollowState::Following: return "following";
    case FollowState::Uncertain: return "uncertain";
    case FollowState::Blocked: return "blocked";
    case FollowState::SafeStop: return "safe_stop";
    case FollowState::NoScan: return "no_scan";
    case FollowState::NoTf: return "no_tf";
    case FollowState::NoLocalization: return "no_localization";
    case FollowState::WaitingNav2: return "waiting_nav2";
    case FollowState::TargetLost: return "target_lost";
    case FollowState::TargetStale: return "target_stale";
    case FollowState::Rejected: return "rejected";
  }
  return "unknown";
}

bool StateReporter::set(FollowState s, const std::string & detail)
{
  detail_ = detail;
  if (s == state_) {
    return false;
  }
  state_ = s;
  return true;
}

bool StateReporter::blocked_persist(double now, double hold, double & held)
{
  if (blocked_since_ < 0.0) {
    blocked_since_ = now;
  }
  held = now - blocked_since_;
  return held >= hold;
}

void StateReporter::count_source(const char * name)
{
  if (name != nullptr && std::strcmp(name, "depth") == 0) {
    ++depth_count_;
  } else if (name != nullptr && std::strcmp(name, "ground") == 0) {
    ++ground_count_;
  }
}

bool StateReporter::take_source_report(
  double now, double & share, int & depth_n, int & ground_n)
{
  if (report_at_ == 0.0) {
    // 第一次调用就把窗口起点定在 10s 后，与 Python 的
    // time.monotonic() + 10.0 一致。
    report_at_ = now + 10.0;
    return false;
  }
  if (now < report_at_) {
    return false;
  }
  report_at_ = now + 30.0;
  depth_n = depth_count_;
  ground_n = ground_count_;
  const int total = depth_count_ + ground_count_;
  depth_count_ = 0;
  ground_count_ = 0;
  if (total <= 0) {
    return false;
  }
  share = static_cast<double>(depth_n) / static_cast<double>(total);
  return true;
}

}  // namespace cerberus_follow_cpp