// WAV 读取：文件 -> 16bit PCM。纯逻辑，只服务离线自检（test_wav）。
#ifndef CERBERUS_VOICE__WAV_READER_HPP_
#define CERBERUS_VOICE__WAV_READER_HPP_

#include <cstdint>
#include <string>
#include <vector>
#include <vector>

namespace cerberus_voice_cpp
{

struct WavPcm
{
  uint32_t sample_rate{0};
  uint16_t channels{0};
  uint16_t bits{0};
  std::vector<int16_t> samples;
};

// 读 WAV 的 data 块。格式错误/文件不存在抛 std::runtime_error，
// 由调用方决定怎么报（本包只在 test_wav 自检里用）。
WavPcm read_wav_pcm(const std::string & path);

}  // namespace cerberus_voice_cpp

#endif  // CERBERUS_VOICE__WAV_READER_HPP_
