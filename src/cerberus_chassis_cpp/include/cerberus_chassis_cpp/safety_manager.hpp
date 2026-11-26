// SafetyManager
// 使能 / 急停锁存 / 清故障，以及下行 flags 的组装。
#pragma once

#include <cstdint>
#include "cerberus_chassis_cpp/protocol.hpp"

namespace cerberus_chassis_cpp
{

class SafetyManager
{
public:
  void set_enable(bool enable)
  {
    std::lock_guard<std::mutex> lk(m_);
    if (enable && estop_latched_) {
      return;   // 锁存期间拒绝置位，否则 ENABLE 与 ESTOP_LATCH 语义矛盾
    }
    enable_ = enable;
  }

  void estop()
  {
    std::lock_guard<std::mutex> lk(m_);
    pending_ |= CMD_ESTOP_LATCH;
    estop_latched_ = true;
    enable_ = false;
  }

  void clear_estop()
  {
    std::lock_guard<std::mutex> lk(m_);
    pending_ |= CMD_CLEAR_ESTOP;
    estop_latched_ = false;
  }

  void clear_fault()
  {
    std::lock_guard<std::mutex> lk(m_);
    pending_ |= CMD_CLEAR_FAULT;
  }

  // 组装本帧要下发的 flags，并清掉一次性命令位
  uint8_t build_flags()
  {
    std::lock_guard<std::mutex> lk(m_);
    const uint8_t flags = static_cast<uint8_t>(
      (enable_ ? CMD_ENABLE : 0) | pending_);
    pending_ = 0;
    return flags;
  }

  bool is_enabled() const
  {
    std::lock_guard<std::mutex> lk(m_);
    return enable_;
  }
  bool is_estop_latched() const
  {
    std::lock_guard<std::mutex> lk(m_);
    return estop_latched_;
  }

private:
  mutable std::mutex m_;
  bool enable_ = false;
  bool estop_latched_ = false;
  uint8_t pending_ = 0;
};

}  // namespace cerberus_chassis_cpp
