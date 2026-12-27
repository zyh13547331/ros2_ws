// DownSeq
// 跨会话单调递增的下行序号。固件对下行命令做重放保护，水位跨会话保留；
// 客户端若从 0 重新计数，新会话的命令会被全部当旧命令丢弃
// （现象：底盘一直停在 DISABLED、不动）。所以序号必须落盘，
// 并在启动时额外预留 JUMP 帧。
#pragma once

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <ios>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include "cerberus_chassis_cpp/util.hpp"

namespace cerberus_chassis_cpp
{

class DownSeq
{
public:
  static constexpr int JUMP = 2000;
  static constexpr double SAVE_INTERVAL_S = 10.0;

  explicit DownSeq(std::string path)
  : path_(std::move(path)), last_save_(mono())
  {
    if (path_.empty()) {
      return;   // 纯内存计数，仅用于离线测试
    }
    value_ = static_cast<uint16_t>((load() + JUMP) & 0xFFFF);
    save();     // 启动立刻落盘，避免刚预留完就崩溃
  }

  uint16_t next()
  {
    std::lock_guard<std::mutex> lk(m_);
    value_ = static_cast<uint16_t>((value_ + 1) & 0xFFFF);
    save_periodically_locked();
    return value_;
  }

  // 【CT-3】advance() 由接收线程（seq_recovery 的 observe）调用，next() 由
  // 发送线程调用；两者必须串行，否则序号撕裂/丢递增；save() 也要串行，
  // 否则两个线程并发写同一个 .tmp 文件可能损坏序号文件。
  uint16_t advance(int delta)
  {
    std::lock_guard<std::mutex> lk(m_);
    value_ = static_cast<uint16_t>((value_ + delta) & 0xFFFF);
    save_locked();
    return value_;
  }

  void save()
  {
    std::lock_guard<std::mutex> lk(m_);
    save_locked();
  }

  uint16_t value() const
  {
    std::lock_guard<std::mutex> lk(m_);
    return value_;
  }
  const std::string & persist_error() const
  {
    std::lock_guard<std::mutex> lk(m_);
    return persist_error_;
  }

private:
  uint16_t load() const
  {
    std::ifstream f(path_);
    if (!f) {
      return 0;
    }
    long v = 0;
    if (!(f >> v)) {
      return 0;  // 内容损坏，当作“没跑过”
    }
    return static_cast<uint16_t>(v & 0xFFFF);
  }

  // 调用方必须持有 m_
  void save_locked()
  {
    if (path_.empty()) {
      return;
    }
    try {
      const std::filesystem::path p(path_);
      if (p.has_parent_path()) {
        std::filesystem::create_directories(p.parent_path());  // 目录可能还不存在
      }
      const std::string tmp = path_ + ".tmp";
      {
        std::ofstream f(tmp, std::ios::trunc);
        if (!f) {
          throw std::runtime_error("open failed");
        }
        f << (value_ & 0xFFFF);
        f.flush();
        if (!f) {
          throw std::runtime_error("write failed");
        }
      }
      std::filesystem::rename(tmp, p);   // 原子替换，避免掉电时留下半个文件
      persist_error_.clear();
    } catch (const std::exception & e) {
      persist_error_ = e.what();
    }
  }

  // 调用方必须持有 m_
  void save_periodically_locked()
  {
    const double now = mono();
    if (now - last_save_ >= SAVE_INTERVAL_S) {
      last_save_ = now;
      save_locked();
    }
  }

  std::string path_;
  mutable std::mutex m_;
  uint16_t value_ = 0;
  std::string persist_error_;
  double last_save_ = 0.0;
};

}  // namespace cerberus_chassis_cpp
