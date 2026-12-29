// VelocityIntent
// cmd_vel -> 左右轮速意图：差速解算、限幅、看门狗超时、轮速死区补偿。
#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "cerberus_chassis_cpp/protocol.hpp"
#include "cerberus_chassis_cpp/util.hpp"

namespace cerberus_chassis_cpp
{

// 只读快照：供接收线程 / 诊断 / 后续 M1/M2/M3 读取，不推进抖振状态。
struct IntentSnapshot
{
  bool dither_active = false;
  int raw_left = 0;             // 死区策略后的原始目标（未做抖振分帧）
  int raw_right = 0;
  int effective_left = 0;       // 最近一次 targets() 实际下发给底盘的值
  int effective_right = 0;
  int last_pulse_left = 0;      // 最近一次非零抖振脉冲
  int last_pulse_right = 0;
  uint64_t tx_seq = 0;          // targets() 调用次数（帧序号）
  int deadband_left_mmps = 0;
  int deadband_right_mmps = 0;
};

class VelocityIntent
{
public:
  VelocityIntent(
    rclcpp::Node * node, double track_mm, int max_mmps, double timeout_s,
    double stall_grace_s, double deadband_mmps, double deadband_floor_mmps,
    bool dither_enabled = false, int dither_pulse_frames = 1)
  : node_(node), track_mm_(track_mm), max_mmps_(max_mmps), timeout_s_(timeout_s),
    stall_grace_s_(stall_grace_s),
    deadband_mmps_(std::abs(deadband_mmps)),
    deadband_configured_mmps_(std::abs(deadband_mmps)),
    deadband_floor_mmps_(std::abs(deadband_floor_mmps)),
    dither_enabled_(dither_enabled),
    dither_pulse_frames_(std::max(1, dither_pulse_frames)) {}

  // 【CT-1 约束】targets() 会推进抖振累积（carry_* / last_pulse_* / tx_seq_），
  // 是「下发动作」，只能在 tx_tick 一处（50Hz）调用。其它线程（接收线程、诊断）
  // 必须用 snapshot()，否则抖振被推进约 3 倍，平均轮速偏离目标。
  std::pair<int, int> targets() const
  {
    std::lock_guard<std::mutex> lk(m_);
    if (!dither_enabled_) {
      last_tx_left_ = left_;
      last_tx_right_ = right_;
      ++tx_seq_;
      return {left_, right_};
    }
    // 抖振必须在【下发节奏】（50Hz）上做，不能在 update_from_twist
    // （cmd_vel 约 6Hz）上做 —— 否则一个脉冲0.17s，车身会一顿一顿。
    // targets() 正是 tx_tick 每 20ms 调用一次的地方，时机正确。
    auto step = [this](
      int raw, double & carry, int & last_pulse, int & remain, int & gap) -> int {
        const int out = dither_step(raw, carry, remain, gap);
        if (out != 0) {
          last_pulse = out;
        }
        return out;
      };
    const int l = step(
      left_, carry_left_, last_pulse_left_, pulse_remain_left_, gap_remain_left_);
    const int r = step(
      right_, carry_right_, last_pulse_right_, pulse_remain_right_, gap_remain_right_);
    last_tx_left_ = l;
    last_tx_right_ = r;
    ++tx_seq_;
    return {l, r};
  }

  // 只读快照：不推进 carry、不改任何抖振状态。可被任意线程调用。
  IntentSnapshot snapshot() const
  {
    std::lock_guard<std::mutex> lk(m_);
    IntentSnapshot s;
    s.dither_active = dither_enabled_;
    s.raw_left = left_;
    s.raw_right = right_;
    s.effective_left = last_tx_left_;
    s.effective_right = last_tx_right_;
    s.last_pulse_left = last_pulse_left_;
    s.last_pulse_right = last_pulse_right_;
    s.tx_seq = tx_seq_;
    s.deadband_left_mmps = static_cast<int>(deadband_mmps_);
    s.deadband_right_mmps = static_cast<int>(deadband_mmps_);
    return s;
  }
  int left() const
  {
    std::lock_guard<std::mutex> lk(m_);
    return left_;
  }
  int right() const
  {
    std::lock_guard<std::mutex> lk(m_);
    return right_;
  }
  // 【步 9/M1】用在线估计值替换死区（<=0 回退配置值）。仅 tx_tick(50Hz) 调用。
  void set_deadband_mmps(double v)
  {
    std::lock_guard<std::mutex> lk(m_);
    deadband_mmps_ = (v > 0.0) ? v : deadband_configured_mmps_;
  }
  // 【步 10/M2a】热降额：拉长脉冲间隔（帧）。0 = 不限制。
  // 降额不改脉冲幅值 —— 幅值掉到死区以下轮子就不转了（见 thermal 调度器注释）。
  void set_dither_gap_frames(int n)
  {
    std::lock_guard<std::mutex> lk(m_);
    dither_gap_frames_ = std::max(0, std::min(n, 100));
  }
  bool expired() const
  {
    std::lock_guard<std::mutex> lk(m_);
    return expired_;
  }
  double timeout_s() const {return timeout_s_;}
  std::optional<double> age() const
  {
    std::lock_guard<std::mutex> lk(m_);
    if (!last_cmd_time_) {
      return std::nullopt;
    }
    return mono() - *last_cmd_time_;
  }

  // Twist(m/s, rad/s) -> 左右轮目标轮速(mm/s)：差速解算 + 限幅，并喂狗
  void update_from_twist(const geometry_msgs::msg::Twist & msg)
  {
    const double v = msg.linear.x * 1000.0;
    const double w = msg.angular.z;
    int vl = static_cast<int>(v - w * track_mm_ / 2.0);
    int vr = static_cast<int>(v + w * track_mm_ / 2.0);
    // 【CT-4】deadband() 会写 carry_*，必须在 m_ 锁内调用（不能在锁外改
    // carry 再进锁，否则与 targets() 的读写竞争 double）。
    vl = std::max(-max_mmps_, std::min(max_mmps_, vl));
    vr = std::max(-max_mmps_, std::min(max_mmps_, vr));
    std::lock_guard<std::mutex> lk(m_);
    left_ = deadband(vl);
    right_ = deadband(vr);
    last_cmd_time_ = mono();
    expired_ = false;
    not_allowed_since_.reset();
  }

  void clear()
  {
    std::lock_guard<std::mutex> lk(m_);
    left_ = right_ = 0;
    // 同时清空抖振余量：否则停车后残留的 carry 会让下一次起步
    // 头几帧多发脉冲，表现为「停稳后又抽一下」。
    clear_dither_locked();
  }

  // 底盘上报「不在受控运行」时延时撤销速度意图（详见 velocity_intent.py）。
  // 立即 clear() 会把刚下发的目标擦成 0：上行 100Hz 而底盘在反向保护/刚使能/
  // 降速瞬间可能有一两帧不带 MOTION_EN，表现为“起步迟钝、偶发不动”。
  bool observe_motion_allowed(bool allowed)
  {
    const double now = mono();
    std::lock_guard<std::mutex> lk(m_);
    if (allowed) {
      not_allowed_since_.reset();
      return false;
    }
    if (!not_allowed_since_) {
      not_allowed_since_ = now;
      return false;
    }
    if (now - *not_allowed_since_ < stall_grace_s_) {
      return false;
    }
    if (left_ == 0 && right_ == 0) {
      return false;
    }
    left_ = right_ = 0;
    clear_dither_locked();
    return true;
  }

  // 在下行定时器里周期调用；只在“刚判定超时”那一刻返回 true
  bool check_timeout()
  {
    if (timeout_s_ <= 0.0) {
      return false;
    }
    std::lock_guard<std::mutex> lk(m_);
    if (!last_cmd_time_) {
      return false;
    }
    if (mono() - *last_cmd_time_ <= timeout_s_) {
      expired_ = false;
      return false;
    }
    if (expired_) {
      return false;
    }
    expired_ = true;
    left_ = right_ = 0;
    clear_dither_locked();
    return true;
  }

private:
  // 调用方必须已持有 m_。清空抖振累积与最近一次下发记录。
  void clear_dither_locked() const
  {
    carry_left_ = carry_right_ = 0.0;
    last_tx_left_ = last_tx_right_ = 0;
    last_pulse_left_ = last_pulse_right_ = 0;
    pulse_remain_left_ = pulse_remain_right_ = 0;
    gap_remain_left_ = gap_remain_right_ = 0;
  }

  // 轮速死区补偿（在 update_from_twist 锁内调用，只做「抬升」不做抖振）。
  //
  // 不开抖振时（旧行为）：(floor, deadband) 抬到 deadband，符号不变。
  // 后果：0~110mm/s 的指令全部塌缩成 110，转角分辨率被锁死在
  //   w_min = 110/(track/2)（car_v3 track=324 时为 0.679 rad/s），
  //   6Hz 控制下每一决策步就是 10°。目标在侧方/后方时，
  //   车不能倒车（min_vel_x=0）又无法原地转，只能边走边转画大弧
  //   —— 实测侧向目标的实际路程是直线的 9.8 倍、横向偏离 2m。
  //
  // 开抖振时：这里【保留】原始目标值（低于死区也不抬升），
  //   真正的「满幅/0 交替」放到 targets() 里按 50Hz 下发节奏做。
  //   见 dither_step()。
  int deadband(int value)
  {
    if (deadband_mmps_ <= 0.0 || value == 0) {
      return value;
    }
    const double mag = std::abs(value);
    if (mag < deadband_floor_mmps_) {
      clear_dither_locked();
      return 0;
    }
    if (mag < deadband_mmps_) {
      if (dither_enabled_) {
        // 保留原始值，交给 targets() 按占空比输出
        return value;
      }
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 15000,
        "轮速 %dmm/s 落在死区，已抬到 ±%.0f（死区补偿）", value, deadband_mmps_);
      return static_cast<int>(deadband_mmps_) * (value > 0 ? 1 : -1);
    }
    return value;
  }

  // 抖振单步：给定原始目标轮速，决定这一帧发满幅还是 0。
  //
  // carry 记录「本该发出但还没发出」的轮速累积量（单位 mm/s·帧）。
  // 每帧累加 |raw|；累积到 >= deadband 就发一次满幅脉冲并扣减。
  //   长期平均 = |raw|，而每个脉冲都是真实能让轮子转起来的死区值。
  // 下行 50Hz、死区 110mm/s 时：
  //   raw=27.5  → 平均 4 帧发一次（等效 27.5mm/s）
  //   raw=55    → 平均 2 帧发一次
  //   raw=110   → 每帧都发（等价于不抖振）
  //
  // dither_pulse_frames_ > 1 时，一个脉冲连续保持 N 帧满幅（脉冲面积 = deadband×N），
  // 脉冲间隔也随之拉长到 N 倍，长期平均仍等于 |raw|，但开关次数降到 1/N：
  // 固件 PWM 软启动（MOTOR_PWM_SLEW_UP）下 20ms 脉冲升不到有效 PWM，
  // 加长后脉冲才真的能使上力（同时减少电流冲击次数）。
  int dither_step(int raw, double & carry, int & remain, int & gap) const
  {
    if (deadband_mmps_ <= 0.0) {
      return raw;
    }
    const double mag = std::abs(raw);
    if (mag == 0.0) {
      carry = 0.0;
      remain = 0;
      return 0;
    }
    if (mag >= deadband_mmps_) {
      carry = 0.0;
      remain = 0;
      return raw;   // 已经够快，原样发
    }
    const double area = deadband_mmps_ * static_cast<double>(dither_pulse_frames_);
    carry += mag;
    // 【步 10/M2a】dither_gap_frames_ > 0 时，一次脉冲之后要静默若干帧才允许
    // 下一次脉冲：平均占空比 = pulse/(pulse+gap)，即热降额。carry 的 above-area
    // 截断保证间隔期间累积的余量不会在解除间隔时连发（无 burst）。
    if (remain <= 0 && gap <= 0 && carry >= area) {
      carry -= area;
      // 防止长时间累积导致连发（例如 raw 极小时）
      if (carry > area) {
        carry = area;
      }
      remain = dither_pulse_frames_;
      gap = dither_gap_frames_;
    }
    if (remain > 0) {
      --remain;
      return static_cast<int>(deadband_mmps_) * (raw > 0 ? 1 : -1);
    }
    if (gap > 0) {
      --gap;   // 静默帧：仍按 0 下发，carry 继续累积（上限被上面的截断限制）
    }
    return 0;
  }

  rclcpp::Node * node_;
  mutable int dither_gap_frames_ = 0;      // 【步 10】热降额：脉冲后静默帧数
  mutable int gap_remain_left_ = 0;
  mutable int gap_remain_right_ = 0;
  double track_mm_;
  int max_mmps_;
  double timeout_s_;
  double stall_grace_s_;
  double deadband_mmps_;
  double deadband_configured_mmps_ = 110.0;   // 配置值（在线估计回退用）
  double deadband_floor_mmps_;
  bool dither_enabled_ = false;
  int dither_pulse_frames_ = 1;   // 一个抖振脉冲连续满幅的帧数（1=旧行为）
  // 左右轮各自的抖振累积量（单位 mm/s·帧）。mutable：targets() 是 const 但
  // 要推进抖振状态。
  mutable double carry_left_ = 0.0;
  mutable double carry_right_ = 0.0;
  mutable int last_tx_left_ = 0;
  mutable int last_tx_right_ = 0;
  mutable int last_pulse_left_ = 0;
  mutable int last_pulse_right_ = 0;
  mutable int pulse_remain_left_ = 0;    // 当前脉冲还剩几帧满幅
  mutable int pulse_remain_right_ = 0;
  mutable uint64_t tx_seq_ = 0;
  mutable std::mutex m_;
  int left_ = 0;
  int right_ = 0;
  std::optional<double> last_cmd_time_;
  bool expired_ = false;
  std::optional<double> not_allowed_since_;
};

}  // namespace cerberus_chassis_cpp
