// StaleSeqRecovery
// 检测"下行序号被判旧命令丢弃"的状态，并自动前跳序号恢复。
#pragma once

#include <algorithm>
#include <cstdint>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "cerberus_chassis_cpp/protocol.hpp"
#include "cerberus_chassis_cpp/util.hpp"

namespace cerberus_chassis_cpp
{

class StaleSeqRecovery
{
public:
  StaleSeqRecovery(DownSeq & seq, rclcpp::Node * node, int step = 0x4001,
    double wait_s = 2.0, int max_attempts = 4, int min_suspect_mmps = 250)
  : seq_(seq), node_(node), step_(step), wait_s_(wait_s),
    max_attempts_(max_attempts), min_suspect_mmps_(min_suspect_mmps) {}

  // 每个上行帧调用一次
  void observe(bool commanding, uint8_t chassis_state, bool motion_enabled,
    int target_mmps, int speed_mmps)
  {
    if (!commanding) {
      reset();
      return;
    }
    const double now = mono();
    if (chassis_state == STATE_RUN) {
      if (speed_mmps > 0) {
        // 轮子真的转了 = 命令被接受，序号没问题。此后不再怀疑，
        // 否则会把“轮子因死区/受阻不转”误判成序号问题，越跳越偏。
        if (!seen_motion_) {
          seen_motion_ = true;
          if (attempts_ > 0) {
            RCLCPP_INFO(node_->get_logger(), "底盘已恢复响应，下行序号恢复正常");
          }
          attempts_ = 0;
        }
        since_.reset();
        gave_up_ = false;
        return;
      }
      if (target_mmps >= 50) {
        last_target_at_ = now;
      }
      // 只有“最近确实还在下发非零目标”才算卡住
      if (!last_target_at_ || now - *last_target_at_ > 2.0) {
        reset();
        return;
      }
      if (seen_motion_ || target_mmps < min_suspect_mmps_) {
        since_.reset();
        return;
      }
      if (!since_) {
        since_ = now;
        return;
      }
      if (now - *since_ >= wait_s_) {
        jump(std::string("底盘报 RUN 但轮速恒为 0") +
          (motion_enabled ? "" : "（且无 MOTION_EN）"));
      }
      return;
    }

    if (chassis_state != STATE_DISABLED) {
      reset();   // ESTOP/OBSTACLE/FAULT/LINK_LOST… 不是序号问题
      return;
    }

    // 形态 A：正在发使能但底盘一直停在 DISABLED
    if (!since_) {
      since_ = now;
      return;
    }
    if (now - *since_ >= wait_s_) {
      jump("底盘一直停在 DISABLED");
    }
  }

private:
  void jump(const std::string & why)
  {
    if (attempts_ >= max_attempts_) {
      if (!gave_up_) {
        gave_up_ = true;   // 只报一次
        RCLCPP_ERROR(
          node_->get_logger(),
          "%s，已前跳序号 %d 次仍未恢复：请确认固件是否还有其它前置条件，"
          "或把序号文件替换到高于上一个客户端的序号（见 down_seq.py）",
          why.c_str(), attempts_);
      }
      return;
    }
    ++attempts_;
    since_ = mono();   // 重新计时，给前跳后的命令留出被接受的时间
    const uint16_t seq = seq_.advance(step_);
    RCLCPP_WARN(
      node_->get_logger(),
      "%s（第 %d/%d 次恢复）：怀疑下行序号被判旧命令丢弃，序号前跳 %d -> %u",
      why.c_str(), attempts_, max_attempts_, step_, static_cast<unsigned>(seq));
  }

  void reset()
  {
    since_.reset();
    last_target_at_.reset();
    seen_motion_ = false;
    attempts_ = 0;
    gave_up_ = false;
  }

  DownSeq & seq_;
  rclcpp::Node * node_;
  int step_;
  double wait_s_;
  int max_attempts_;
  int min_suspect_mmps_;
  int attempts_ = 0;
  std::optional<double> since_;
  std::optional<double> last_target_at_;
  bool seen_motion_ = false;
  bool gave_up_ = false;
};

}  // namespace cerberus_chassis_cpp
