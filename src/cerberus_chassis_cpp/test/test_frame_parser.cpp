// FrameStreamParser 增量解析单测（R24）
//
// 覆盖：逐字节喂入、粘包、垃圾前缀再同步、CRC 坏帧、长度错帧、下行帧。
// 纯逻辑，不依赖 ROS 运行时。
#include <cstdio>
#include <vector>

#include "cerberus_chassis_cpp/protocol.hpp"

using namespace cerberus_chassis_cpp;

static int g_fail = 0;

static void check(const char * name, bool ok)
{
  if (ok) {
    std::printf("  OK   %s\n", name);
  } else {
    std::printf("  FAIL %s\n", name);
    ++g_fail;
  }
}

static std::vector<uint8_t> make_up(uint16_t seq, int32_t sl, int32_t sr)
{
  std::vector<uint8_t> f(UP_LEN, 0);
  f[0] = HEAD1;
  f[1] = HEAD2;
  f[2] = static_cast<uint8_t>(UP_LEN);
  f[3] = TYPE_UP;
  uint8_t * p = f.data() + UP_PAYLOAD_OFF;
  wr_u16(p + 0, seq);
  wr_u32(p + 2, 12345u);
  p[6] = STATE_RUN;
  p[7] = FLAG_LINK_OK | FLAG_MOTION_EN;
  wr_u32(p + 8, static_cast<uint32_t>(sl));
  wr_u32(p + 12, static_cast<uint32_t>(sr));
  wr_u16(f.data() + UP_LEN - 3, crc16_ccitt(f.data() + 2, UP_LEN - 5));
  f[UP_LEN - 1] = TAIL;
  return f;
}

static std::vector<uint8_t> make_down(uint16_t seq, int32_t tl, int32_t tr)
{
  uint8_t out[DOWN_LEN] = {0};
  build_down(out, seq, tl, tr, CMD_ENABLE, 0);
  return std::vector<uint8_t>(out, out + DOWN_LEN);
}

int main()
{
  std::printf("=== FrameStreamParser 单测 ===\n");

  // 1) 逐字节喂入一个完整上行帧
  {
    FrameStreamParser parser(true);
    const auto f = make_up(7, 111, 222);
    int hits = 0;
    UpFrame up;
    bool parsed = false;
    for (uint8_t b : f) {
      if (parser.push(b)) {
        ++hits;
        parsed = parse_up(parser.buf(), parser.length(), up);
      }
    }
    check("byte-by-byte: 命中 1 帧", hits == 1);
    check("byte-by-byte: parse_up 通过", parsed);
    check("byte-by-byte: seq=7", up.seq == 7);
    check("byte-by-byte: speed_left=111", up.speed_left == 111);
    check("byte-by-byte: speed_right=222", up.speed_right == 222);
    check("byte-by-byte: state=RUN", up.state == STATE_RUN);
  }

  // 2) 两帧粘包（一次喂两个完整帧）
  {
    FrameStreamParser parser(true);
    auto f1 = make_up(1, 10, 20);
    auto f2 = make_up(2, 30, 40);
    std::vector<uint8_t> all = f1;
    all.insert(all.end(), f2.begin(), f2.end());
    int hits = 0;
    for (uint8_t b : all) {
      if (parser.push(b)) {++hits;}
    }
    check("sticky: 两帧都解出", hits == 2);
    check("sticky: stat_ok==2", parser.stat_ok == 2);
  }

  // 3) 垃圾前缀 + 有效帧（再同步）
  {
    FrameStreamParser parser(true);
    std::vector<uint8_t> stream = {0x00, 0x11, 0xFF, 0xAA, 0x00};
    const auto f = make_up(9, 5, 6);
    stream.insert(stream.end(), f.begin(), f.end());
    int hits = 0;
    for (uint8_t b : stream) {
      if (parser.push(b)) {++hits;}
    }
    check("garbage prefix: 仍能解出 1 帧", hits == 1);
  }

  // 4) CRC 错帧被丢弃
  {
    FrameStreamParser parser(true);
    auto f = make_up(3, 1, 2);
    f[UP_PAYLOAD_OFF + 8] ^= 0x01;   // 改 payload，不改 CRC
    int hits = 0;
    for (uint8_t b : f) {
      if (parser.push(b)) {++hits;}
    }
    check("bad crc: 不解出帧", hits == 0);
    check("bad crc: stat_crc_err>=1", parser.stat_crc_err >= 1);
  }

  // 5) 长度字段错误 -> 计 len_err 并自动再同步
  {
    FrameStreamParser parser(true);
    auto f = make_up(4, 1, 2);
    f[2] = 0x20;   // 错误长度
    int hits = 0;
    for (uint8_t b : f) {
      if (parser.push(b)) {++hits;}
    }
    check("bad len: 不解出帧", hits == 0);
    check("bad len: stat_len_err>=1", parser.stat_len_err >= 1);
  }

  // 6) 下行帧解析
  {
    FrameStreamParser parser(false);
    const auto f = make_down(11, 180, -180);
    int hits = 0;
    DownCmd c;
    bool ok = false;
    for (uint8_t b : f) {
      if (parser.push(b)) {
        ++hits;
        ok = parse_down(parser.buf(), parser.length(), c);
      }
    }
    check("down: 命中 1 帧", hits == 1);
    check("down: parse_down 通过", ok);
    check("down: seq=11", c.seq == 11);
    check("down: target_left=180", c.target_left == 180);
    check("down: target_right=-180", c.target_right == -180);
    check("down: enable flag", c.enable());
  }

  // 7) 半帧后 mid_frame 为 true
  {
    FrameStreamParser parser(true);
    const auto f = make_up(5, 1, 2);
    for (size_t i = 0; i < 10; ++i) {
      parser.push(f[i]);
    }
    check("mid_frame: 半帧状态为 true", parser.mid_frame());
  }

  std::printf(g_fail == 0 ? "全部通过\n" : "有 %d 项失败\n", g_fail);
  return g_fail == 0 ? 0 : 1;
}
