// SerialLink
// 串口字节层 + 协议层：打开/配置 tty、接收线程解析上行帧、发送下行帧。
#pragma once

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <atomic>
#include <cerrno>
#include <chrono>

using namespace std::chrono_literals;
#include <cstring>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include "cerberus_chassis_cpp/down_seq.hpp"
#include "cerberus_chassis_cpp/protocol.hpp"

namespace cerberus_chassis_cpp
{

// 波特率 -> termios 常量。只被 SerialLink 使用，故留在本头文件。
inline int baud_to_speed(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default:
      throw std::runtime_error("unsupported baud: " + std::to_string(baud));
  }
}

class SerialLink
{
public:
  using FrameCb = std::function<void(const UpFrame &)>;

  SerialLink(std::string port, int baud, std::string seq_path)
  : port_(std::move(port)), seq_(std::move(seq_path)), parser_(true)
  {
    fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      throw std::runtime_error("open " + port_ + " failed: " + std::strerror(errno));
    }
    termios tio{};
    if (::tcgetattr(fd_, &tio) != 0) {
      ::close(fd_);
      fd_ = -1;
      throw std::runtime_error("tcgetattr failed: " + std::string(std::strerror(errno)));
    }
    ::cfmakeraw(&tio);
    const int spd = baud_to_speed(baud);
    ::cfsetispeed(&tio, spd);
    ::cfsetospeed(&tio, spd);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CRTSCTS;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 1;   // 最多阻塞 100ms：有字节立刻返回，避免空转耗 CPU
    if (::tcsetattr(fd_, TCSANOW, &tio) != 0) {
      ::close(fd_);
      fd_ = -1;
      throw std::runtime_error("tcsetattr failed: " + std::string(std::strerror(errno)));
    }
    // 必须清掉 O_NONBLOCK：留着它 read() 会立刻返回 EAGAIN，VTIME 不生效，
    // 接收线程变成忙等（和 rclpy spin_once 那个坑一样，白烧一个核）。
    const int fl = ::fcntl(fd_, F_GETFL, 0);
    if (fl >= 0) {
      ::fcntl(fd_, F_SETFL, fl & ~O_NONBLOCK);
    }
    ::tcflush(fd_, TCIOFLUSH);
  }

  ~SerialLink() {stop();}

  void set_callback(FrameCb cb) {cb_ = std::move(cb);}

  void start()
  {
    running_ = true;
    th_ = std::thread(&SerialLink::rx_loop, this);
  }

  void stop()
  {
    running_ = false;
    if (th_.joinable()) {
      th_.join();
    }
    if (fd_ >= 0) {
      seq_.save();    // 退出前把序号落盘，避免下次启动预留不到位
      ::close(fd_);
      fd_ = -1;
    }
  }

  // 发送下行帧
  void send_down(int vL, int vR, uint8_t flags)
  {
    uint16_t seq;
    {
      std::lock_guard<std::mutex> lk(seq_mutex_);
      seq = seq_.next();
    }
    uint8_t frame[DOWN_LEN];
    build_down(frame, seq, vL, vR, flags);
    if (fd_ >= 0) {
      // 串口拔出/写失败不应把上层控制循环带崩
      ssize_t n = ::write(fd_, frame, DOWN_LEN);
      (void)n;
    }
  }

  // 链路是否存活（按最后一次合法上行帧判定）
  bool is_alive() const
  {
    const int64_t t = last_rx_ns_.load();
    if (t == 0) {
      return false;
    }
    const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    return (now - t) < static_cast<int64_t>(LINK_TIMEOUT_MS) * 1000000LL;
  }

  DownSeq & seq() {return seq_;}
  const std::string & persist_error() const {return seq_.persist_error();}

private:
  void rx_loop()
  {
    uint8_t buf[256];
    UpFrame f;
    while (running_) {
      const ssize_t n = ::read(fd_, buf, sizeof(buf));
      if (n > 0) {
        for (ssize_t i = 0; i < n; ++i) {
          if (!parser_.push(buf[i])) {
            continue;
          }
          if (parse_up(parser_.buf(), parser_.length(), f)) {
            last_rx_ns_.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::steady_clock::now().time_since_epoch()).count());
            if (cb_) {
              cb_(f);
            }
          }
        }
      } else if (n < 0 && errno != EAGAIN && errno != EINTR) {
        std::this_thread::sleep_for(2ms);   // 设备异常，别忙等
      }
    }
  }

  std::string port_;
  int fd_ = -1;
  FrameStreamParser parser_;
  DownSeq seq_;
  std::mutex seq_mutex_;
  std::atomic<bool> running_{false};
  std::atomic<int64_t> last_rx_ns_{0};
  std::thread th_;
  FrameCb cb_;
};

}  // namespace cerberus_chassis_cpp
