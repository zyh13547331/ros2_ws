// 验证轮速死区抖振的等效平均速度正确。
//
// 核心不变量：长期平均轮速必须等于原始指令值。
// 如果这条不成立，车会走偏（角速度偏大或偏小）。
//
// 抖振在 targets() 上做（对应 50Hz 下发节奏），不在 update_from_twist
// 上做 —— 所以测平均值必须按「每次 targets() 算一帧」。
#include <cmath>
#include <cstdio>
#include <memory>

#include "cerberus_chassis_cpp/velocity_intent.hpp"
#include "rclcpp/rclcpp.hpp"

namespace {

int g_fail = 0;

void check(const char * name, bool ok, double got, double want)
{
  if (ok) {
    std::printf("  OK   %-46s got=%.2f\n", name, got);
  } else {
    std::printf("  FAIL %-46s got=%.2f want=%.2f\n", name, got, want);
    ++g_fail;
  }
}

// 设一次目标（模拟 cmd_vel 6Hz），然后按 50Hz 取样 N 次求左轮平均。
double avg_left(double wz, bool dither, int N = 1000)
{
  auto node = std::make_shared<rclcpp::Node>("dither_test");
  cerberus_chassis_cpp::VelocityIntent vi(
    node.get(), 324.0, 500, 1.0, 0.3, 110.0, 20.0, dither);
  geometry_msgs::msg::Twist msg;
  msg.angular.z = wz;
  vi.update_from_twist(msg);
  double sum = 0.0;
  for (int i = 0; i < N; ++i) {
    sum += vi.targets().first;   // 抖振发生在这里
  }
  return sum / N;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::printf("=== 关抖振（旧行为）：死区内一律 110 ===\n");
  {
    double a = avg_left(0.3, false);   // 0.3*162 = 48.6 mm/s
    check("w=0.3 -> 左轮恒 -110（塌缩）", std::abs(a + 110.0) < 0.5, a, -110);
  }
  std::printf("=== 开抖振：平均应接近原始指令 ===\n");
  {
    struct Case {double wz, want;} cs[] = {
      {0.2, 0.2 * 162.0},
      {0.4, 0.4 * 162.0},
      {0.6, 0.6 * 162.0},
    };
    for (auto & c : cs) {
      double a = std::abs(avg_left(c.wz, true));
      double r = 100.0 * std::abs(a - c.want) / c.want;
      char buf[90];
      std::snprintf(buf, sizeof(buf), "w=%.1f 平均%.1f / 目标%.1f (误差%.0f%%)",
        c.wz, a, c.want, r);
      check(buf, r < 15.0, a, c.want);
    }
  }
  std::printf("=== 边界：>= 死区原样透传 ===\n");
  {
    double a = std::abs(avg_left(1.2, true));   // 1.2*162 = 194.4 > 110
    check("w=1.2 -> 194.4 透传", std::abs(a - 194.4) < 1.0, a, 194.4);
  }
  std::printf("=== 边界：floor 以下归零 ===\n");
  {
    double a = std::abs(avg_left(0.1, true));   // 16.2 < floor 20
    check("w=0.1 (10.5 < floor) 恒 0", a < 0.01, a, 0);
  }
  std::printf("=== CT-1：snapshot() 不推进抖振 ===\n");
  {
    auto node = std::make_shared<rclcpp::Node>("snapshot_test");
    cerberus_chassis_cpp::VelocityIntent vi(
      node.get(), 324.0, 500, 1.0, 0.3, 110.0, 20.0, true);
    geometry_msgs::msg::Twist msg;
    msg.angular.z = 0.4;   // 左轮 ≈ -64.8mm/s
    vi.update_from_twist(msg);
    // 模拟接收线程每帧都调 snapshot()（旧代码这里是 targets()）
    double sum = 0.0;
    for (int i = 0; i < 1000; ++i) {
      (void)vi.snapshot();
      sum += vi.targets().first;
    }
    double avg = sum / 1000.0;
    check("snapshot 不改变平均速度", std::abs(avg + 64.8) < 3.0, avg, -64.8);
    // snapshot 的 effective 应与最近一次 targets() 一致
    auto snap = vi.snapshot();
    check("snapshot.tx_seq == 1000", snap.tx_seq == 1000, snap.tx_seq, 1000);
    check("snapshot.raw_left == -64", snap.raw_left == -64, snap.raw_left, -64);
    check("snapshot.dither_active", snap.dither_active, snap.dither_active, 1);
  }
  std::printf("=== clear() 后无残留脉冲 ===\n");
  {
    auto node = std::make_shared<rclcpp::Node>("clear_test");
    cerberus_chassis_cpp::VelocityIntent vi(
      node.get(), 324.0, 500, 1.0, 0.3, 110.0, 20.0, true);
    geometry_msgs::msg::Twist msg;
    msg.linear.x = 0.05;   // 50mm/s，抖振会先累积
    vi.update_from_twist(msg);
    (void)vi.targets();    // 可能仍为 0（carry < 110）
    vi.clear();
    auto snap = vi.snapshot();
    check("clear 后 raw 为 0", snap.raw_left == 0 && snap.raw_right == 0,
      snap.raw_left + snap.raw_right, 0);
    check("clear 后 last_pulse 为 0",
      snap.last_pulse_left == 0 && snap.last_pulse_right == 0,
      snap.last_pulse_left + snap.last_pulse_right, 0);
    // 停稳后第一帧不应因残留 carry 直接发脉冲
    int first = vi.targets().first;
    check("clear 后首帧不发脉冲", first == 0, first, 0);
  }
  std::printf("=== dither_pulse_frames=4：脉冲宽 4 帧，平均仍等于目标 ===\n");
  {
    auto node = std::make_shared<rclcpp::Node>("pulse_frames_test");
    cerberus_chassis_cpp::VelocityIntent vi(
      node.get(), 324.0, 500, 1.0, 0.3, 110.0, 20.0, true, 4);
    geometry_msgs::msg::Twist msg;
    msg.linear.x = 0.04;   // 左右轮 40mm/s
    vi.update_from_twist(msg);
    double sum = 0.0;
    int pulse_run = 0, max_run = 0;
    int prev = 0;
    for (int i = 0; i < 2000; ++i) {
      int v = vi.targets().first;
      sum += v;
      if (v != 0) {
        if (++pulse_run > max_run) max_run = pulse_run;
      } else {
        pulse_run = 0;
      }
      prev = v;
    }
    (void)prev;
    double avg = sum / 2000.0;
    check("pulse=4 平均 = 40", std::abs(avg - 40.0) < 3.0, avg, 40);
    check("脉冲宽度 = 4 帧", max_run == 4, max_run, 4);
  }

  std::printf("=== 步 10 热降额：拉长脉冲间隔（gap），幅值不变、无连发 ===\n");
  {
    auto node = std::make_shared<rclcpp::Node>("thermal_gap_test");
    cerberus_chassis_cpp::VelocityIntent vi(
      node.get(), 324.0, 500, 1.0, 0.3, 110.0, 20.0, true, 4);
    geometry_msgs::msg::Twist msg;
    msg.linear.x = 0.08;   // 左右轮 80mm/s（抖振区间）
    vi.update_from_twist(msg);
    // 先跑稳态（无 gap）：平均应≈80
    double sum0 = 0.0;
    for (int i = 0; i < 2000; ++i) {sum0 += vi.targets().first;}
    const double avg0 = sum0 / 2000.0;
    // 打开 gap=6 帧（等价 derate≈0.4）：平均应明显下降，但脉冲幅值仍是死区值
    vi.set_dither_gap_frames(6);
    int max_run = 0, run = 0;
    double sum = 0.0;
    int amp = 0;
    for (int i = 0; i < 4000; ++i) {
      const int v = vi.targets().first;
      sum += v;
      if (v != 0) {
        amp = std::abs(v);
        if (++run > max_run) {max_run = run;}
      } else {
        run = 0;
      }
    }
    const double avg = sum / 4000.0;
    check("无 gap 时平均≈80", std::abs(avg0 - 80.0) < 6.0, avg0, 80);
    check("开 gap 后平均下降（≤0.6*80）", avg < 48.0, avg, 48);
    check("脉冲幅值仍为死区值 110", amp == 110, amp, 110);
    check("脉冲宽度仍为 4 帧（无 burst）", max_run == 4, max_run, 4);
    // 关掉 gap 后能回到原平均
    vi.set_dither_gap_frames(0);
    double sum2 = 0.0;
    for (int i = 0; i < 2000; ++i) {sum2 += vi.targets().first;}
    const double avg2 = sum2 / 2000.0;
    check("gap 归零后平均恢复≈80", std::abs(avg2 - 80.0) < 8.0, avg2, 80);
  }

  rclcpp::shutdown();
  std::printf("\n%s\n", g_fail == 0 ? "全部通过" : "有失败项");
  return g_fail == 0 ? 0 : 1;
}