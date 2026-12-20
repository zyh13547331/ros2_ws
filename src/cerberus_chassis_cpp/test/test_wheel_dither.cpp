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

  rclcpp::shutdown();
  std::printf("\n%s\n", g_fail == 0 ? "全部通过" : "有失败项");
  return g_fail == 0 ? 0 : 1;
}