#include "cerberus_probe_cpp/png.hpp"

#include <zlib.h>

#include <cstring>

namespace cerberus_probe_cpp
{

namespace
{

void put_u32(std::string & out, uint32_t v)
{
  // PNG 全部大端
  out.push_back(static_cast<char>((v >> 24) & 0xFF));
  out.push_back(static_cast<char>((v >> 16) & 0xFF));
  out.push_back(static_cast<char>((v >> 8) & 0xFF));
  out.push_back(static_cast<char>(v & 0xFF));
}

void put_chunk(std::string & out, const char * tag, const std::string & data)
{
  put_u32(out, static_cast<uint32_t>(data.size()));
  const size_t start = out.size();
  out.append(tag, 4);
  out += data;
  // CRC 覆盖 type + data
  const auto crc = crc32(0L, reinterpret_cast<const Bytef *>(out.data() + start),
      static_cast<uInt>(4 + data.size()));
  put_u32(out, static_cast<uint32_t>(crc));
}

}  // namespace

std::string encode_png_rgb(const uint8_t * rgb, int w, int h)
{
  // 每行前置 filter byte 0（None），这是 PNG 的强制行格式
  std::string raw;
  raw.reserve(static_cast<size_t>(h) * (1 + static_cast<size_t>(w) * 3));
  for (int y = 0; y < h; ++y) {
    raw.push_back('\0');
    raw.append(reinterpret_cast<const char *>(rgb + static_cast<size_t>(y) * w * 3),
      static_cast<size_t>(w) * 3);
  }

  uLongf comp_len = compressBound(static_cast<uLong>(raw.size()));
  std::string comp(comp_len, '\0');
  if (compress2(reinterpret_cast<Bytef *>(&comp[0]), &comp_len,
      reinterpret_cast<const Bytef *>(raw.data()), static_cast<uLong>(raw.size()), 6) != Z_OK)
  {
    return {};
  }
  comp.resize(comp_len);

  std::string png("\x89PNG\r\n\x1a\n", 8);
  std::string ihdr;
  put_u32(ihdr, static_cast<uint32_t>(w));
  put_u32(ihdr, static_cast<uint32_t>(h));
  ihdr.push_back(8);    // bit depth
  ihdr.push_back(2);    // color type: truecolor RGB
  ihdr.push_back(0);    // compression
  ihdr.push_back(0);    // filter
  ihdr.push_back(0);    // interlace
  put_chunk(png, "IHDR", ihdr);
  put_chunk(png, "IDAT", comp);
  put_chunk(png, "IEND", std::string());
  return png;
}

}  // namespace cerberus_probe_cpp
