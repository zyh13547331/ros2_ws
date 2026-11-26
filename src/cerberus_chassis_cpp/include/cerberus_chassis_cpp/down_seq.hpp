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
    value_ = static_cast<uint16_t>((value_ + 1) & 0xFFFF);
    save_periodically();
    return value_;
  }

  uint16_t advance(int delta)
  {
    value_ = static_cast<uint16_t>((value_ + delta) & 0xFFFF);
    save();
    return value_;
  }

  void save()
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

  uint16_t value() const {return value_;}
  const std::string & persist_error() const {return persist_error_;}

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

  void save_periodically()
  {
    const double now = mono();
    if (now - last_save_ >= SAVE_INTERVAL_S) {
      last_save_ = now;
      save();
    }
  }

  std::string path_;
  uint16_t value_ = 0;
  std::string persist_error_;
  double last_save_ = 0.0;
};

}  // namespace cerberus_chassis_cpp
