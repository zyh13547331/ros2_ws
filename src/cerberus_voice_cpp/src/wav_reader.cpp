#include "cerberus_voice_cpp/wav_reader.hpp"

#include <cstring>
#include <fstream>
#include <stdexcept>

namespace cerberus_voice_cpp
{

namespace
{

uint32_t read_le32(const uint8_t * p)
{
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
    (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

uint16_t read_le16(const uint8_t * p)
{
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

}  // namespace

WavPcm read_wav_pcm(const std::string & path)
{
  std::ifstream f(path, std::ios::binary);
  if (!f) {
    throw std::runtime_error("打不开文件：" + path);
  }

  auto rd32 = [&f]() -> uint32_t {
      uint8_t b[4];
      f.read(reinterpret_cast<char *>(b), 4);
      return read_le32(b);
    };

  // 逐块扫描 RIFF：不能假设固定 44 字节头——很多 wav 在 data 前还有
  // LIST/fact 等块。fmt 给格式，data 给 PCM。
  char tag[4] = {0};
  f.read(tag, 4);   // RIFF
  rd32();           // 文件长度（不校验，破文件常见）
  f.read(tag, 4);   // WAVE
  if (std::memcmp(tag, "WAVE", 4) != 0) {
    throw std::runtime_error("不是 WAV（缺 WAVE 标记）：" + path);
  }

  WavPcm out;
  bool have_fmt = false;
  std::streamoff data_start = -1;
  uint32_t data_declared = 0;
  while (f) {
    std::streampos chunk_at = f.tellg();
    char id[4] = {0};
    if (!f.read(id, 4)) {
      break;
    }
    const uint32_t size = rd32();
    if (std::memcmp(id, "fmt ", 4) == 0) {
      std::vector<uint8_t> buf(size);
      f.read(reinterpret_cast<char *>(buf.data()), size);
      out.channels = read_le16(buf.data() + 2);
      out.sample_rate = read_le32(buf.data() + 4);
      out.bits = read_le16(buf.data() + 14);
      have_fmt = true;
    } else if (std::memcmp(id, "data", 4) == 0) {
      data_start = chunk_at + std::streampos(8);
      data_declared = size;
      break;  // data 是最后一个有效块
    }
    // 块按偶数字节对齐，跳过节尾填充
    f.seekg(chunk_at + std::streampos(8 + size + (size & 1)));
  }
  if (!have_fmt || data_start < 0) {
    throw std::runtime_error("缺 fmt/data 块：" + path);
  }

  // data 块的 size 字段在流式写入的 wav 里常常不准（只记了部分长度），
  // 以文件真实剩余字节为准——这也是 Python wave 模块的做法。
  f.seekg(0, std::ios::end);
  const std::streamoff avail = f.tellg() - data_start;
  uint32_t data_bytes = data_declared;
  if (avail > 0 && static_cast<std::streamoff>(data_bytes) > avail) {
    data_bytes = static_cast<uint32_t>(avail);
  }
  // 【P3】奇数 data_bytes 时 samples 只分配了 data_bytes/2 个 int16
  // （= data_bytes 字节向下取整），直接 read data_bytes 会越界写 1 字节。
  // 按偶数截断读取。
  data_bytes &= ~1u;
  out.samples.resize(data_bytes / 2);
  f.seekg(data_start);
  f.read(reinterpret_cast<char *>(out.samples.data()), data_bytes);
  return out;
}

}  // namespace cerberus_voice_cpp
