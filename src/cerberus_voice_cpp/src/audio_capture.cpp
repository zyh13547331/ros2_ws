#include "cerberus_voice_cpp/audio_capture.hpp"

namespace cerberus_voice_cpp
{

AlsaCapture::~AlsaCapture()
{
  close();
}

bool AlsaCapture::open(
  const std::string & device, uint32_t sample_rate, uint32_t frames_per_period,
  std::string & error)
{
  close();
  int err = snd_pcm_open(&pcm_, device.c_str(), SND_PCM_STREAM_CAPTURE, 0);
  if (err < 0) {
    error = "打开 " + device + " 失败：" + snd_strerror(err) +
      "（arecord -l 看可用设备）";
    pcm_ = nullptr;
    return false;
  }
  snd_pcm_hw_params_t * hw;
  snd_pcm_hw_params_alloca(&hw);
  snd_pcm_hw_params_any(pcm_, hw);
  // 只硬性要求：交错访问 / S16_LE / 单声道 / 目标采样率。
  // period/buffer 交给驱动自选（set_*_near 不校验返回值）——default 走
  // pulseaudio 插件时，强制精确 period_size 会被判 Invalid argument，
  // 而 arecord 之所以能开就是因为它不钉死这些。
  bool ok =
    snd_pcm_hw_params_set_access(pcm_, hw, SND_PCM_ACCESS_RW_INTERLEAVED) == 0 &&
    snd_pcm_hw_params_set_format(pcm_, hw, SND_PCM_FORMAT_S16_LE) == 0 &&
    snd_pcm_hw_params_set_channels(pcm_, hw, 1) == 0;
  unsigned int rate = sample_rate;
  ok = ok && snd_pcm_hw_params_set_rate_near(pcm_, hw, &rate, nullptr) == 0 &&
    rate == sample_rate;
  snd_pcm_uframes_t period = frames_per_period;
  snd_pcm_hw_params_set_period_size_near(pcm_, hw, &period, nullptr);  // best-effort
  snd_pcm_uframes_t buffer = period * 4;
  snd_pcm_hw_params_set_buffer_size_near(pcm_, hw, &buffer);          // best-effort
  if (!ok || snd_pcm_hw_params(pcm_, hw) < 0) {
    error = "配置 " + device + " 为 " + std::to_string(sample_rate) +
      "Hz/mono/S16 失败";
    close();
    return false;
  }
  return true;
}

void AlsaCapture::close()
{
  if (pcm_) {
    snd_pcm_close(pcm_);
    pcm_ = nullptr;
  }
}

int AlsaCapture::read(int16_t * out, uint32_t frames)
{
  const snd_pcm_sframes_t got = snd_pcm_readi(pcm_, out, frames);
  if (got == -EPIPE) {  // overrun：驱动缓冲溢出，恢复后重试即可
    snd_pcm_prepare(pcm_);
    return 0;
  }
  if (got < 0) {
    last_error_ = snd_strerror(static_cast<int>(got));
    snd_pcm_prepare(pcm_);  // 尽量自救，调用方下一轮还读不出来再退
    return static_cast<int>(got);
  }
  return static_cast<int>(got);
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
  while (off < n) {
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
    off += static_cast<uint32_t>(w);
  }
  snd_pcm_drain(pcm_);  // 把驱动缓冲里剩下的样本放完再返回
  return true;
}

}  // namespace cerberus_voice_cpp
