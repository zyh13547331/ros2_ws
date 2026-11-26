// RDK X5 <-> GD32F407VET6 协议编解码（C++ 版，与 cerberus_chassis/x5_protocol.py
// 以及固件 SYSTEM/comm/comm_protocol.c 逐字段对应）
//
// 帧结构:  AA 55 | len | type | payload... | crc16(LE) | BB
//   len   : 整帧字节数
//   crc16 : CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, 不反转, 无末异或)
//           范围 = frame[2 : len-3]（len/type + payload）
//   多字节一律小端
//
// 上行 0x01 (STM32 -> X5, 100Hz, 60 字节) / 下行 0x02 (X5 -> STM32, 19 字节)。
// 字段偏移见 x5_protocol.py 顶部表格，这里只做机械搬运，不做任何解释性修改。
#ifndef CERBERUS_CHASSIS_CPP__PROTOCOL_HPP_
#define CERBERUS_CHASSIS_CPP__PROTOCOL_HPP_

#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <vector>

namespace cerberus_chassis_cpp
{

// ======================= 常量 =======================
constexpr uint8_t HEAD1 = 0xAA;
constexpr uint8_t HEAD2 = 0x55;
constexpr uint8_t TAIL = 0xBB;
constexpr uint8_t TYPE_UP = 0x01;
constexpr uint8_t TYPE_DOWN = 0x02;
constexpr size_t UP_LEN = 60;
constexpr size_t DOWN_LEN = 19;
constexpr size_t UP_PAYLOAD_OFF = 4;
constexpr size_t UP_PAYLOAD_LEN = 53;
constexpr size_t DOWN_PAYLOAD_OFF = 4;
constexpr size_t DOWN_PAYLOAD_LEN = 12;

constexpr uint16_t US_INVALID = 0xFFFF;
constexpr uint8_t BATTERY_PCT_UNKNOWN = 0xFF;

// ---- 底盘状态（ChassisState_t）----
constexpr uint8_t STATE_BOOT = 0;
constexpr uint8_t STATE_DISABLED = 1;
constexpr uint8_t STATE_RUN = 2;
constexpr uint8_t STATE_LINK_LOST = 3;
constexpr uint8_t STATE_ESTOP = 4;
constexpr uint8_t STATE_OBSTACLE = 5;
constexpr uint8_t STATE_SENSOR_FAULT = 6;
constexpr uint8_t STATE_FAULT = 7;

// ---- 上行 flags ----
constexpr uint8_t FLAG_LINK_OK = 0x01;
constexpr uint8_t FLAG_MOTION_EN = 0x02;
constexpr uint8_t FLAG_ESTOP = 0x04;
constexpr uint8_t FLAG_OBSTACLE = 0x08;
constexpr uint8_t FLAG_IMU_STALE = 0x10;
constexpr uint8_t FLAG_US_STALE = 0x20;
constexpr uint8_t FLAG_FAULT = 0x40;
constexpr uint8_t FLAG_CMD_EXPIRED = 0x80;

// ---- 下行 flags ----
constexpr uint8_t CMD_ENABLE = 0x01;
constexpr uint8_t CMD_CLEAR_ESTOP = 0x02;
constexpr uint8_t CMD_CLEAR_FAULT = 0x04;
constexpr uint8_t CMD_ESTOP_LATCH = 0x08;

// ---- 底盘限幅（对应 chassis.h）----
constexpr int CHASSIS_MAX_WHEEL_MMPS = 500;
constexpr int CHASSIS_MAX_CMD_MMPS = 2000;
constexpr uint8_t CMD_TTL_DEFAULT_10MS = 20;
constexpr uint8_t CMD_TTL_MIN_10MS = 5;
constexpr uint8_t CMD_TTL_MAX_10MS = 100;
constexpr int LINK_TIMEOUT_MS = 500;

// ======================= CRC =======================
inline uint16_t crc16_ccitt(const uint8_t * data, size_t len)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int b = 0; b < 8; ++b) {
      if (crc & 0x8000) {
        crc = static_cast<uint16_t>((crc << 1) ^ 0x1021);
      } else {
        crc = static_cast<uint16_t>(crc << 1);
      }
    }
  }
  return crc;
}

// ======================= 小端读写 =======================
inline uint16_t rd_u16(const uint8_t * p) {return static_cast<uint16_t>(p[0] | (p[1] << 8));}
inline int16_t rd_i16(const uint8_t * p) {return static_cast<int16_t>(rd_u16(p));}
inline uint32_t rd_u32(const uint8_t * p)
{
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}
inline int32_t rd_i32(const uint8_t * p) {return static_cast<int32_t>(rd_u32(p));}
inline float rd_f32(const uint8_t * p)
{
  uint32_t v = rd_u32(p);
  float f;
  std::memcpy(&f, &v, sizeof(f));
  return f;
}
inline void wr_u16(uint8_t * p, uint16_t v)
{
  p[0] = static_cast<uint8_t>(v & 0xFF);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}
inline void wr_u32(uint8_t * p, uint32_t v)
{
  p[0] = static_cast<uint8_t>(v & 0xFF);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
  p[2] = static_cast<uint8_t>((v >> 16) & 0xFF);
  p[3] = static_cast<uint8_t>((v >> 24) & 0xFF);
}

// ======================= 数据结构 =======================
struct UpFrame
{
  uint16_t seq = 0;
  uint32_t t_ms = 0;
  uint8_t state = 0;
  uint8_t flags = 0;
  int32_t speed_left = 0;
  int32_t speed_right = 0;
  double yaw = 0.0;      // 度
  double pitch = 0.0;
  double roll = 0.0;
  uint16_t us_left = US_INVALID;
  uint16_t us_center = US_INVALID;
  uint16_t us_right = US_INVALID;
  uint8_t us_age_10ms = 0;
  uint8_t gps_fix = 0;
  uint8_t gps_sat = 0;
  float longitude = 0.0f;
  float latitude = 0.0f;
  float altitude = 0.0f;
  uint8_t fault_code = 0;
  uint8_t reset_reason = 0;
  uint8_t imu_age_10ms = 0;
  uint16_t rx_err_cnt = 0;
  uint16_t tx_drop_cnt = 0;
  uint16_t batt_mv = 0;
  uint8_t batt_pct = BATTERY_PCT_UNKNOWN;

  uint8_t * mutable_raw() {return raw_;}
  const uint8_t * raw() const {return raw_;}

  std::string state_name() const;
  std::string flag_names() const;             // "LINK_OK,MOTION_EN" 或 ""
  std::optional<int> us_age_ms() const;       // nullopt = 从未更新
  std::optional<int> imu_age_ms() const;
  std::optional<double> batt_voltage_v() const;
  std::optional<int> batt_percent() const;
  std::string batt_text() const;
  // 底盘是否真的在受控运行（不是“收到使能”就算）
  bool motion_allowed() const
  {
    return state == STATE_RUN && (flags & FLAG_MOTION_EN) != 0;
  }

  // 原始 60 字节，解析成功后填好，诊断/日志需要整帧时可用
  uint8_t raw_[UP_LEN] = {0};
};

struct DownCmd
{
  uint16_t seq = 0;
  uint8_t flags = 0;
  uint8_t ttl_10ms = 0;
  int32_t target_left = 0;
  int32_t target_right = 0;
  bool enable() const {return (flags & CMD_ENABLE) != 0;}
};

// ======================= 帧构造 / 解析 =======================
// 构造下行指令帧（19 字节）
inline void build_down(
  uint8_t out[DOWN_LEN], uint16_t seq, int32_t target_left, int32_t target_right,
  uint8_t flags, uint8_t ttl_10ms = 0)
{
  out[0] = HEAD1;
  out[1] = HEAD2;
  out[2] = static_cast<uint8_t>(DOWN_LEN);
  out[3] = TYPE_DOWN;
  wr_u16(out + 4, seq);
  out[6] = flags;
  out[7] = ttl_10ms;
  wr_u32(out + 8, static_cast<uint32_t>(target_left));
  wr_u32(out + 12, static_cast<uint32_t>(target_right));
  wr_u16(out + 16, crc16_ccitt(out + 2, DOWN_LEN - 5));  // [2, len-3)
  out[18] = TAIL;
}

// 解析上行帧；任何校验失败返回 false
inline bool parse_up(const uint8_t * frame, size_t len, UpFrame & f)
{
  if (len != UP_LEN) {
    return false;
  }
  if (frame[0] != HEAD1 || frame[1] != HEAD2) {
    return false;
  }
  if (frame[2] != UP_LEN || frame[3] != TYPE_UP || frame[UP_LEN - 1] != TAIL) {
    return false;
  }
  if (crc16_ccitt(frame + 2, UP_LEN - 5) != rd_u16(frame + UP_LEN - 3)) {
    return false;
  }

  const uint8_t * p = frame + UP_PAYLOAD_OFF;
  f.seq = rd_u16(p + 0);
  f.t_ms = rd_u32(p + 2);
  f.state = p[6];
  f.flags = p[7];
  f.speed_left = rd_i32(p + 8);
  f.speed_right = rd_i32(p + 12);
  f.yaw = rd_i16(p + 16) / 100.0;
  f.pitch = rd_i16(p + 18) / 100.0;
  f.roll = rd_i16(p + 20) / 100.0;
  f.us_left = rd_u16(p + 22);
  f.us_center = rd_u16(p + 24);
  f.us_right = rd_u16(p + 26);
  f.us_age_10ms = p[28];
  f.gps_fix = p[29];
  f.gps_sat = p[30];
  f.longitude = rd_f32(p + 31);
  f.latitude = rd_f32(p + 35);
  f.altitude = rd_f32(p + 39);
  f.fault_code = p[43];
  f.reset_reason = p[44];
  f.imu_age_10ms = p[45];
  f.rx_err_cnt = rd_u16(p + 46);
  f.tx_drop_cnt = rd_u16(p + 48);
  f.batt_mv = rd_u16(p + 50);
  f.batt_pct = p[52];
  std::memcpy(f.raw_, frame, UP_LEN);
  return true;
}

inline bool parse_down(const uint8_t * frame, size_t len, DownCmd & c)
{
  if (len != DOWN_LEN) {
    return false;
  }
  if (frame[0] != HEAD1 || frame[1] != HEAD2) {
    return false;
  }
  if (frame[2] != DOWN_LEN || frame[3] != TYPE_DOWN || frame[DOWN_LEN - 1] != TAIL) {
    return false;
  }
  if (crc16_ccitt(frame + 2, DOWN_LEN - 5) != rd_u16(frame + DOWN_LEN - 3)) {
    return false;
  }
  const uint8_t * p = frame + DOWN_PAYLOAD_OFF;
  c.seq = rd_u16(p + 0);
  c.flags = p[2];
  c.ttl_10ms = p[3];
  c.target_left = rd_i32(p + 4);
  c.target_right = rd_i32(p + 8);
  return true;
}

// ======================= 增量解析器（镜像 C 侧 CommRx_Push）=======================
// 与 x5_protocol.FrameStreamParser 的 8 状态机逐行一致：丢字节/插噪/半帧/
// 连续帧/校验错 的行为必须和固件一样，否则抓包比对会得出错误结论。
class FrameStreamParser
{
public:
  enum State {RX_H1, RX_H2, RX_LEN, RX_TYPE, RX_PAYLOAD, RX_CRC1, RX_CRC2, RX_TAIL};

  explicit FrameStreamParser(bool expect_up)
  : length_(expect_up ? UP_LEN : DOWN_LEN),
    type_(expect_up ? TYPE_UP : TYPE_DOWN) {}

  // 喂入一个字节；凑齐一帧时返回 true 并填好 buf()
  bool push(uint8_t byte)
  {
    switch (state_) {
      case RX_H1:
        if (byte == HEAD1) {
          buf_[0] = byte;
          idx_ = 1;
          state_ = RX_H2;
        }
        break;
      case RX_H2:
        if (byte == HEAD2) {
          buf_[1] = byte;
          idx_ = 2;
          state_ = RX_LEN;
        } else if (byte == HEAD1) {
          buf_[0] = byte;
          idx_ = 1;
        } else {
          state_ = RX_H1;
        }
        break;
      case RX_LEN:
        if (byte != length_) {
          ++stat_len_err;
          abort(byte);
        } else {
          buf_[idx_++] = byte;
          state_ = RX_TYPE;
        }
        break;
      case RX_TYPE:
        if (byte != type_) {
          ++stat_type_err;
          abort(byte);
        } else {
          buf_[idx_++] = byte;
          state_ = RX_PAYLOAD;
        }
        break;
      case RX_PAYLOAD:
        if (idx_ >= length_) {
          ++stat_resync;
          abort(byte);
        } else {
          buf_[idx_++] = byte;
          if (idx_ >= length_ - 3) {
            state_ = RX_CRC1;
          }
        }
        break;
      case RX_CRC1:
        buf_[idx_++] = byte;
        state_ = RX_CRC2;
        break;
      case RX_CRC2:
        buf_[idx_++] = byte;
        state_ = RX_TAIL;
        break;
      case RX_TAIL:
        if (byte != TAIL) {
          ++stat_tail_err;
          abort(byte);
          return false;
        }
        if (idx_ != length_ - 1) {
          ++stat_resync;
          abort(byte);
          return false;
        }
        if (crc16_ccitt(buf_ + 2, length_ - 5) != rd_u16(buf_ + length_ - 3)) {
          ++stat_crc_err;
          abort(byte);
          return false;
        }
        buf_[idx_] = byte;   // 存入帧尾，保证返回的是完整整帧
        ++stat_ok;
        idx_ = 0;
        state_ = RX_H1;
        return true;
    }
    return false;
  }

  const uint8_t * buf() const {return buf_;}
  size_t length() const {return length_;}
  bool mid_frame() const {return state_ != RX_H1;}

  uint32_t stat_ok = 0;
  uint32_t stat_crc_err = 0;
  uint32_t stat_len_err = 0;
  uint32_t stat_type_err = 0;
  uint32_t stat_tail_err = 0;
  uint32_t stat_resync = 0;

private:
  // 丢弃当前半帧；若本字节可能是新帧头则保留，避免丢掉紧跟的帧
  void abort(uint8_t byte)
  {
    state_ = RX_H1;
    idx_ = 0;
    if (byte == HEAD1) {
      buf_[0] = byte;
      idx_ = 1;
      state_ = RX_H2;
    }
  }

  size_t length_;
  uint8_t type_;
  State state_ = RX_H1;
  size_t idx_ = 0;
  uint8_t buf_[UP_LEN] = {0};
};

// 与 C 侧 CommSeq_IsNewer() 一致：有符号 16 位回绕语义
inline bool seq_is_newer(uint16_t last, uint16_t seq)
{
  uint16_t d = static_cast<uint16_t>(seq - last);
  return d > 0 && d < 0x8000;
}

}  // namespace cerberus_chassis_cpp

#endif  // CERBERUS_CHASSIS_CPP__PROTOCOL_HPP_
