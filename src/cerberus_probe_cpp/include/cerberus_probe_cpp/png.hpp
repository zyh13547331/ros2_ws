// 最小 PNG 编码器：RGB8 -> PNG 字节流，只用 zlib。
// 1:1 移植自 ros_probe.py 的 _encode_png；不引入 libpng/PIL，保持依赖最小。
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace cerberus_probe_cpp
{

// h*w*3 的 RGB 数据（行优先）-> PNG 字节流
std::string encode_png_rgb(const uint8_t * rgb, int w, int h);

}  // namespace cerberus_probe_cpp
