// ALSA 麦克风采集：RAII 包装，只负责「打开设备 + 按周期读 PCM」。
// 不做重采样/增益/VAD——那些是调用方的事，这里只管设备。
//
// 同一个头里还有 AlsaPlayback：对称的放音包装（应答提示音用），
// 都围绕 ALSA 设备生命周期，拆两个文件没必要。
#ifndef CERBERUS_VOICE__AUDIO_CAPTURE_HPP_
#define CERBERUS_VOICE__AUDIO_CAPTURE_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include <alsa/asoundlib.h>

namespace cerberus_voice_cpp
{

class AlsaCapture
{
public:
  AlsaCapture() = default;
  ~AlsaCapture();
  // 独占句柄，禁止拷贝/搬移（close 只能发生一次）
  AlsaCapture(const AlsaCapture &) = delete;
  AlsaCapture & operator=(const AlsaCapture &) = delete;

  // 打开并配置为 目标采样率/单声道/S16_LE/指定周期长度。
  // 失败返回 false，error 带人话说明（直接可进日志）。
  bool open(
    const std::string & device, uint32_t sample_rate, uint32_t frames_per_period,
    std::string & error);
  void close();

  // 读 frames 帧到 out。
  //   > 0：实际读到的帧数
  //   = 0：瞬时错误（overrun 等），内部已恢复，调用方 continue 重试即可
  //   < 0：不可恢复，调用方应退出循环
  int read(int16_t * out, uint32_t frames);

  // 最近一次 read 失败的描述（供日志）
  const std::string & last_error() const {return last_error_;}

private:
  snd_pcm_t * pcm_{nullptr};
  std::string last_error_;
};

// 放音：把一段 16k/mono/S16 PCM 播出（唤醒应答「在的」）。
// 与采集分开两个句柄：voicehat 是全双工，播提示音时不能停录音，
// 否则「在的」之后紧接着下的指令会被吃掉。
class AlsaPlayback
{
public:
  AlsaPlayback() = default;
  ~AlsaPlayback();
  AlsaPlayback(const AlsaPlayback &) = delete;
  AlsaPlayback & operator=(const AlsaPlayback &) = delete;

  // 打开放音设备并配成 16k/mono/S16。失败返回 false + error。
  bool open(const std::string & device, uint32_t sample_rate, std::string & error);
  void close();

  // 阻塞播完一段样本（调用方放独立线程，别卡采集）。
  // 返回 false 表示设备错误，内部已尝试 prepare 恢复。
  bool play(const int16_t * samples, uint32_t n);

  const std::string & last_error() const {return last_error_;}

private:
  snd_pcm_t * pcm_{nullptr};
  std::string last_error_;
};

}  // namespace cerberus_voice_cpp

#endif  // CERBERUS_VOICE__AUDIO_CAPTURE_HPP_
