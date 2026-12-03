// ALSA 麦克风采集：RAII 包装，只负责「打开设备 + 按周期读 PCM」。
// 例外：格式转换（位深/声道/重采样）必须在这里做，见 open() 的注释。
//
// 同一个头里还有 AlsaPlayback：对称的放音包装（应答提示音用），
// 都围绕 ALSA 设备生命周期，拆两个文件没必要。
#ifndef CERBERUS_VOICE__AUDIO_CAPTURE_HPP_
#define CERBERUS_VOICE__AUDIO_CAPTURE_HPP_

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <alsa/asoundlib.h>

namespace cerberus_voice_cpp
{

// 二阶 IIR（低通用）。放在 namespace 作用域是为了让 .cpp 里的
// 滤波器设计函数能访问到——嵌在类里是私有的，静态自由函数拿不到。
struct Biquad
{
  double b0{1}, b1{0}, b2{0}, a1{0}, a2{0}, z1{0}, z2{0};
  float process(float x)
  {
    const double y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return static_cast<float>(y);
  }
  void reset() {z1 = z2 = 0.0;}
};

class AlsaCapture
{
public:
  AlsaCapture() = default;
  ~AlsaCapture();
  // 独占句柄，禁止拷贝/搬移（close 只能发生一次）
  AlsaCapture(const AlsaCapture &) = delete;
  AlsaCapture & operator=(const AlsaCapture &) = delete;

  // 打开并配置采集。
  //
  // 优先按【设备原生格式】打开（voicehat 实测只支持 S32_LE/2ch/48k），
  // 再由本类自己做 下混 + 抗混叠 + 重采样 转成 out_rate/mono/S16。
  //
  // 为什么不交给 plughw：实测 plughw 把 S32 降到 S16 时取的是【低 16 位】，
  // 而信号在高 16 位里，结果整段录音塌成白噪声（动态范围仅 1.4dB），
  // VAD 因此永远切不出句子 —— 表现就是"叫不醒"。
  // 自己做转换后同样素材动态范围回到 31dB。
  //
  // 对传入的 ALSA 设备名依次尝试 S32_LE/2ch -> S32_LE/1ch ->
  // S16_LE/2ch -> S16_LE/1ch，第一个能配置成功的组合生效。
  bool open(
    const std::string & device, uint32_t sample_rate, uint32_t frames_per_period,
    std::string & error);
  void close();

  // 读 frames 个【输出采样】（out_rate/mono/S16）到 out，内部已转换。
  //   > 0：实际读到的采样数（正常等于 frames）
  //   = 0：瞬时错误（overrun 等），内部已恢复，调用方 continue 重试即可
  //   < 0：不可恢复，调用方应退出循环
  int read(int16_t * out, uint32_t frames);

  // 实际协商到的采集参数（日志/诊断用）
  uint32_t in_rate() const {return in_rate_;}
  unsigned int in_channels() const {return in_ch_;}
  const char * in_format_name() const;

  // 强制使用某个声道（诊断用）。
  //    -1：正常下混——(L+R)/2（默认）。实测两路是同一信号的复制，平均安全。
  //   >=0：只用该声道，绕过下混。
  void set_mic_channel(int ch) {mic_channel_ = ch;}
  int mic_channel() const {return mic_channel_;}

  // 最近一次 read 失败的描述（供日志）
  const std::string & last_error() const {return last_error_;}

private:
  // 从设备读一批原生帧，转换后追加到 fifo_。返回读到的原生帧数，<0 表示不可恢复。
  int pull_native(uint32_t want_out);


  snd_pcm_t * pcm_{nullptr};
  std::string last_error_;

  // 协商到的原生参数
  snd_pcm_format_t in_fmt_{SND_PCM_FORMAT_S16_LE};
  unsigned int in_ch_{1};
  uint32_t in_rate_{16000};
  uint32_t out_rate_{16000};

  // 已转换好、还没被 read() 取走的样本
  std::vector<int16_t> fifo_;
  std::vector<uint8_t> raw_;

  // 下一输出采样位置相对当前输入批次开头的偏移（输入帧单位）。
  // 跨批次时减去本批长度；降采样时该值可能大于 1。
  double phase_{0.0};
  // 上一批滤波后的最后一个单声道样本，作为跨块插值的左邻点。
  float prev_{0.0f};
  bool has_prev_{false};

  // 抗混叠低通（降采样前必须滤波，否则 8k 以上的噪声会折进语音带）
  Biquad lp_;
  bool lp_on_{false};

  // 强制单路（-1 = 正常下混取平均）。实测两路是同一信号复制，无需选道。
  int mic_channel_{-1};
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
