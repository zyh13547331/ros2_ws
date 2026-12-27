#include "cerberus_voice_cpp/audio_capture.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

namespace cerberus_voice_cpp
{

AlsaCapture::~AlsaCapture()
{
  close();
}

const char * AlsaCapture::in_format_name() const
{
  switch (in_fmt_) {
    case SND_PCM_FORMAT_S32_LE: return "S32_LE";
    case SND_PCM_FORMAT_S16_LE: return "S16_LE";
    default: return "?";
  }
}

// 二阶 Butterworth 低通（Q = 1/sqrt(2)），截止 = 0.45 * 输出奈奎斯特。
// 降采样前必须滤波：48k->16k 时 8k 以上的能量会折进 0~8k，
// 把语音带淹掉，VAD/ASR 都会失效。
// fc、fs 使用 Hz；下面先求归一化后的系数，Biquad::process() 使用 Direct Form II。
static void design_lowpass(Biquad & q, double fc, double fs)
{
  const double w = 2.0 * M_PI * fc / fs;
  const double cw = std::cos(w), sw = std::sin(w);
  const double alpha = sw / (2.0 * 0.7071);         // Q = 1/sqrt(2)
  const double a0 = 1.0 + alpha;
  q.b0 = (1.0 - cw) / 2.0 / a0;
  q.b1 = (1.0 - cw) / a0;
  q.b2 = q.b0;
  q.a1 = -2.0 * cw / a0;
  q.a2 = (1.0 - alpha) / a0;
  q.z1 = q.z2 = 0.0;
}

bool AlsaCapture::open(
  const std::string & device, uint32_t sample_rate, uint32_t frames_per_period,
  std::string & error)
{
  close();
  // 重新打开时清除上次设备留下的缓存和插值上下文，不能把旧音频拼到新流。
  fifo_.clear();
  phase_ = 0.0;
  has_prev_ = false;
  out_rate_ = sample_rate;

  // 候选格式优先级：先尝试设备常见的 S32_LE，再退到 S16_LE；
  // 每种位深先试双声道，再试单声道。第一个硬件参数配置成功的组合生效。
  struct Cand {snd_pcm_format_t fmt; unsigned int ch;};
  const Cand cands[] = {
    {SND_PCM_FORMAT_S32_LE, 2},
    {SND_PCM_FORMAT_S32_LE, 1},
    {SND_PCM_FORMAT_S16_LE, 2},
    {SND_PCM_FORMAT_S16_LE, 1},
  };

  std::string last_err;
  for (const auto & c : cands) {
    int err = snd_pcm_open(&pcm_, device.c_str(), SND_PCM_STREAM_CAPTURE, 0);
    if (err < 0) {
      error = "打开 " + device + " 失败：" + snd_strerror(err) +
        "（arecord -l 看可用设备）";
      pcm_ = nullptr;
      return false;   // 设备打不开，换格式也没用
    }
    snd_pcm_hw_params_t * hw;
    snd_pcm_hw_params_alloca(&hw);
    snd_pcm_hw_params_any(pcm_, hw);
    bool ok =
      snd_pcm_hw_params_set_access(pcm_, hw, SND_PCM_ACCESS_RW_INTERLEAVED) == 0 &&
      snd_pcm_hw_params_set_format(pcm_, hw, c.fmt) == 0 &&
      snd_pcm_hw_params_set_channels(pcm_, hw, c.ch) == 0;
    // rate 是 ALSA 协商的原生采样率；后续由本类重采样到 out_rate_，
    // 因此采集设备不必原生支持识别器的输出采样率。
    unsigned int rate = sample_rate;
    ok = ok && snd_pcm_hw_params_set_rate_near(pcm_, hw, &rate, nullptr) == 0 && rate > 0;
    if (ok) {
      // 每个 period 约 20ms，buffer 留四个 period 吸收调度抖动。
      snd_pcm_uframes_t period = static_cast<snd_pcm_uframes_t>(
        std::max<uint32_t>(64, rate / 50));
      snd_pcm_hw_params_set_period_size_near(pcm_, hw, &period, nullptr);
      snd_pcm_uframes_t buffer = period * 4;
      snd_pcm_hw_params_set_buffer_size_near(pcm_, hw, &buffer);
      ok = snd_pcm_hw_params(pcm_, hw) == 0;
    } else {
      last_err = "格式/声道不匹配";
    }
    if (ok) {
      in_fmt_ = c.fmt;
      in_ch_ = c.ch;
      in_rate_ = rate;
      // 抗混叠滤波器：只在降采样时需要
      lp_on_ = in_rate_ > out_rate_;
      if (lp_on_) {
        design_lowpass(lp_, 0.45 * out_rate_ / 2.0, static_cast<double>(in_rate_));
      }
      // 预留转换后样本空间，减少 read() 周期内 fifo_ 扩容；不限制其最大长度。
      fifo_.reserve(frames_per_period * 8);
      raw_.clear();

      return true;
    }
    snd_pcm_close(pcm_);
    pcm_ = nullptr;
    if (last_err.empty()) {
      last_err = "配置失败";
    }
  }
  error = "配置 " + device + " 失败：" + last_err;
  return false;
}

void AlsaCapture::close()
{
  if (pcm_) {
    snd_pcm_close(pcm_);
    pcm_ = nullptr;
  }
  // PCM 句柄关闭后丢弃未交付的输出和跨块状态，下一次 open() 从新流起点开始。
  fifo_.clear();
  raw_.clear();
  phase_ = 0.0;
  has_prev_ = false;
}

// 从设备读一批原生帧，做 下混 -> 抗混叠 -> 重采样 -> S16，追加进 fifo_。
// 返回读到的原生帧数；<0 不可恢复。
int AlsaCapture::pull_native(uint32_t want_out)
{
  if (!pcm_) {
    return -1;
  }
  // 输入/输出采样率之比。按目标输出数估算本次所需输入帧，并多读少量边界余量，
  // 使插值访问相邻样本时仍有数据；实际产出数由分块相位决定。
  const double ratio = static_cast<double>(in_rate_) / out_rate_;
  uint32_t want = static_cast<uint32_t>(std::ceil(want_out * ratio)) + 8;
  const size_t bps = (in_fmt_ == SND_PCM_FORMAT_S32_LE) ? 4 : 2;
  // ALSA 的 interleaved 一帧包含全部声道，因此字节数 = 帧数 * 声道数 * 每样本字节数。
  raw_.resize(static_cast<size_t>(want) * in_ch_ * bps);

  const snd_pcm_sframes_t got = snd_pcm_readi(pcm_, raw_.data(), want);
  if (got == -EPIPE) {
    // overrun 后恢复 ALSA 状态；返回 0 让上层把它当作瞬时中断并重试。
    snd_pcm_prepare(pcm_);
    return 0;
  }
  if (got < 0) {
    last_error_ = snd_strerror(static_cast<int>(got));
    snd_pcm_prepare(pcm_);
    return static_cast<int>(got);
  }
  if (got == 0) {
    return 0;
  }
  const size_t n = static_cast<size_t>(got);

  // 1) 下混到单声道浮点。S32_LE/S16_LE 分别除以满量程，归一化到约 [-1, 1)。
  //
  // 【2026-11-28 19:38 实测结论】voicehat 的 2ch 不是两个麦克风，而是
  // 同一个信号被送进两个 I2S 槽位：正前方说话时两路 lag=0（0.000ms）、
  // 归一化相关 0.93~0.99、增益差 -0.7dB。两个独立的物理麦克风不可能
  // 出现这种关系（只有几何上完全重合才会）。
  // 因此取平均是安全的下混方式：实测平均后只比单路低 0.2~0.5dB
  // （同相相加不损失），噪声底 -66.9 -> -69.6dB。
  //
  // 为什么不再"挑一路"：之前按能量/干净度自动选道，实测会选错
  // （出现过右声道比左低 28dB 时被选中，电平骤降），而平均对两路
  // 的偏差不敏感，更稳。要强制单路可设 mic_channel: 0/1。
  static thread_local std::vector<float> mono;
  mono.resize(n);
  const bool is32 = (in_fmt_ == SND_PCM_FORMAT_S32_LE);
  if (mic_channel_ >= 0 && in_ch_ > 1) {
    // 强制单路（诊断用）
    const int c = std::min(static_cast<int>(mic_channel_), static_cast<int>(in_ch_) - 1);
    if (is32) {
      const int32_t * p = reinterpret_cast<const int32_t *>(raw_.data());
      for (size_t i = 0; i < n; ++i) {
        mono[i] = static_cast<float>(static_cast<double>(p[i * in_ch_ + c]) / 2147483648.0);
      }
    } else {
      const int16_t * p = reinterpret_cast<const int16_t *>(raw_.data());
      for (size_t i = 0; i < n; ++i) {
        mono[i] = static_cast<float>(static_cast<double>(p[i * in_ch_ + c]) / 32768.0);
      }
    }
  } else if (is32) {
    const int32_t * p = reinterpret_cast<const int32_t *>(raw_.data());
    for (size_t i = 0; i < n; ++i) {
      double acc = 0.0;
      for (unsigned int c = 0; c < in_ch_; ++c) {
        acc += static_cast<double>(p[i * in_ch_ + c]) / 2147483648.0;
      }
      mono[i] = static_cast<float>(acc / in_ch_);
    }
  } else {
    const int16_t * p = reinterpret_cast<const int16_t *>(raw_.data());
    for (size_t i = 0; i < n; ++i) {
      double acc = 0.0;
      for (unsigned int c = 0; c < in_ch_; ++c) {
        acc += static_cast<double>(p[i * in_ch_ + c]) / 32768.0;
      }
      mono[i] = static_cast<float>(acc / in_ch_);
    }
  }

  // 2) 抗混叠低通
  if (lp_on_) {
    // lp_ 的 IIR 延迟状态跨 read 批次保留，避免每个批次边界都重新起滤波器。
    for (size_t i = 0; i < n; ++i) {
      mono[i] = lp_.process(mono[i]);
    }
  }

  // 3) 线性插值重采样 -> out_rate。每产出一个样本，输入位置前进 ratio 帧。
  // phase_ 是下一输出位置相对本批开头的偏移；降采样时可大于 1。
  const double step = ratio;
  double pos = phase_;
  while (pos < static_cast<double>(n)) {
    const size_t i0 = static_cast<size_t>(pos);
    const double frac = pos - static_cast<double>(i0);
    // 线性插值：pos 落在 i0-1 与 i0 之间；i0==0 时左侧样本取上一批末样本。
    float a, b;
    if (i0 == 0) {
      a = has_prev_ ? prev_ : mono[0];
      b = mono[0];
    } else {
      a = mono[i0 - 1];
      b = mono[i0];
    }
    const float v = a + static_cast<float>((b - a) * frac);
    int s = static_cast<int>(std::lround(v * 32767.0f));
    if (s > 32767) {
      s = 32767;
    }
    if (s < -32768) {
      s = -32768;
    }
    fifo_.push_back(static_cast<int16_t>(s));
    pos += step;
  }
  // 扣除本批帧数，把下一输出位置换算到下一批坐标；同时保留末样本用于跨块插值。
  phase_ = pos - static_cast<double>(n);
  if (phase_ < 0.0) {
    phase_ = 0.0;
  }
  prev_ = mono[n - 1];
  has_prev_ = true;
  return static_cast<int>(n);
}

int AlsaCapture::read(int16_t * out, uint32_t frames)
{
  if (!pcm_) {
    return -1;
  }
  // 尽量攒够 frames 个输出采样；最多读取 8 批原生数据，限制异常设备下的循环时间。
  int guard = 0;
  while (fifo_.size() < frames && guard < 8) {
    const int r = pull_native(frames);
    if (r < 0) {
      return r;
    }
    if (r == 0) {
      break;   // 瞬时错误，交给调用方重试
    }
    ++guard;
  }
  const size_t take = std::min<size_t>(frames, fifo_.size());
  if (take == 0) {
    return 0;
  }
  std::copy(fifo_.begin(), fifo_.begin() + static_cast<long>(take), out);
  fifo_.erase(fifo_.begin(), fifo_.begin() + static_cast<long>(take));
  return static_cast<int>(take);
}

// ------------------------------------------------------------------ 放音

AlsaPlayback::~AlsaPlayback()
{
  close();
}

bool AlsaPlayback::open(const std::string & device, uint32_t sample_rate, std::string & error)
{
  close();
  int err = snd_pcm_open(&pcm_, device.c_str(), SND_PCM_STREAM_PLAYBACK, 0);
  if (err < 0) {
    error = "打开播放设备 " + device + " 失败：" + snd_strerror(err);
    pcm_ = nullptr;
    return false;
  }
  snd_pcm_hw_params_t * hw;
  snd_pcm_hw_params_alloca(&hw);
  snd_pcm_hw_params_any(pcm_, hw);
  bool ok =
    snd_pcm_hw_params_set_access(pcm_, hw, SND_PCM_ACCESS_RW_INTERLEAVED) == 0 &&
    snd_pcm_hw_params_set_format(pcm_, hw, SND_PCM_FORMAT_S16_LE) == 0 &&
    snd_pcm_hw_params_set_channels(pcm_, hw, 1) == 0;
  // 播放端不做重采样；必须协商到请求的采样率，否则 WAV 样本播放速度/音高会改变。
  unsigned int rate = sample_rate;
  ok = ok && snd_pcm_hw_params_set_rate_near(pcm_, hw, &rate, nullptr) == 0 &&
    rate == sample_rate;
  if (!ok || snd_pcm_hw_params(pcm_, hw) < 0) {
    error = "配置播放设备 " + device + " 为 " + std::to_string(sample_rate) + "Hz/mono/S16 失败";
    close();
    return false;
  }
  return true;
}

void AlsaPlayback::close()
{
  if (pcm_) {
    snd_pcm_close(pcm_);
    pcm_ = nullptr;
  }
}

bool AlsaPlayback::play(const int16_t * samples, uint32_t n)
{
  if (!pcm_) {
    last_error_ = "播放设备未打开";
    return false;
  }
  uint32_t off = 0;
  int zero_streak = 0;
  while (off < n) {
    // snd_pcm_writei 可能只接受部分帧，按实际写入量推进，直到整段音频都入队。
    const snd_pcm_sframes_t w = snd_pcm_writei(pcm_, samples + off, n - off);
    if (w == -EPIPE) {  // underrun：缓冲被抽干，prepare 后续写
      snd_pcm_prepare(pcm_);
      continue;
    }
    if (w < 0) {
      last_error_ = snd_strerror(static_cast<int>(w));
      snd_pcm_prepare(pcm_);
      return false;
    }
    if (w == 0) {
      // 【PV-6】writei 返回 0 不能 busy-loop（设备异常时会忙等卡死），
      // 等一小会儿重试，连续多次仍 0 则判失败退出。
      if (++zero_streak > 100) {
        last_error_ = "snd_pcm_writei 持续返回 0";
        return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      continue;
    }
    zero_streak = 0;
    off += static_cast<uint32_t>(w);
  }
  // 【PV-6】drain 无超时：设备异常时放音线程会永久阻塞、麦克风被占用。
  // 改为非阻塞 drain 轮询，超时直接放弃剩余缓冲。
  {
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
      const int r = snd_pcm_drain(pcm_);
      if (r == 0) {
        break;
      }
      if (r != -EAGAIN) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
  return true;
}

}  // namespace cerberus_voice_cpp
