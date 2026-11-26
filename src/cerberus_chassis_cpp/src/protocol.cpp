// UpFrame 的展示辅助（状态名/flags 名/电池文本），与 x5_protocol.UpFrame 的
// property 一一对应。只影响日志与诊断可读性，不参与控制。
#include <array>
#include <cstdio>
#include <utility>

#include "cerberus_chassis_cpp/protocol.hpp"

namespace cerberus_chassis_cpp
{

namespace
{
const std::array<const char *, 8> kStateNames = {
  "BOOT", "DISABLED", "RUN", "LINK_LOST", "ESTOP", "OBSTACLE", "SENSOR_FAULT", "FAULT"};

const std::array<std::pair<uint8_t, const char *>, 8> kFlagNames = {{
  {FLAG_LINK_OK, "LINK_OK"},
  {FLAG_MOTION_EN, "MOTION_EN"},
  {FLAG_ESTOP, "ESTOP"},
  {FLAG_OBSTACLE, "OBSTACLE"},
  {FLAG_IMU_STALE, "IMU_STALE"},
  {FLAG_US_STALE, "US_STALE"},
  {FLAG_FAULT, "FAULT"},
  {FLAG_CMD_EXPIRED, "CMD_EXPIRED"},
}};
}  // namespace

std::string UpFrame::state_name() const
{
  if (state < kStateNames.size()) {
    return kStateNames[state];
  }
  return "?" + std::to_string(state);
}

std::string UpFrame::flag_names() const
{
  std::string out;
  for (const auto & kv : kFlagNames) {
    if (flags & kv.first) {
      if (!out.empty()) {
        out += ',';
      }
      out += kv.second;
    }
  }
  return out;
}

std::optional<int> UpFrame::us_age_ms() const
{
  if (us_age_10ms == 0xFF) {
    return std::nullopt;
  }
  return static_cast<int>(us_age_10ms) * 10;
}

std::optional<int> UpFrame::imu_age_ms() const
{
  if (imu_age_10ms == 0xFF) {
    return std::nullopt;
  }
  return static_cast<int>(imu_age_10ms) * 10;
}

std::optional<double> UpFrame::batt_voltage_v() const
{
  if (batt_mv == 0) {
    return std::nullopt;
  }
  return batt_mv / 1000.0;
}

std::optional<int> UpFrame::batt_percent() const
{
  if (batt_pct == BATTERY_PCT_UNKNOWN) {
    return std::nullopt;
  }
  return static_cast<int>(batt_pct);
}

std::string UpFrame::batt_text() const
{
  const auto v = batt_voltage_v();
  if (!v) {
    return "-";
  }
  const auto p = batt_percent();
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.2fV/%s", *v, p ? std::to_string(*p).c_str() : "?");
  return buf;
}

}  // namespace cerberus_chassis_cpp
