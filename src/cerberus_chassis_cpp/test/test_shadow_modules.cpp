// 三项增强影子模块（步 6/7/8）的纯逻辑单元测试。
//
// 影子阶段的核心不变量：
//   * 模块默认关闭 / 只算不生效；
//   * 输出在边界条件下有界、不产生 NaN/负值；
//   * 关闭/非抖振时平滑模块直通（与原始一致）；
//   * 热模型单调升温、冷却衰减、分档带迟滞。
#include <cmath>
#include <cstdio>
#include <vector>

#include "cerberus_chassis_cpp/deadband_estimator.hpp"
#include "cerberus_chassis_cpp/odom_dither_smoother.hpp"
#include "cerberus_chassis_cpp/thermal_dither_scheduler.hpp"

namespace {

int g_fail = 0;

void check(const char * name, bool ok, double got = 0.0, double want = 0.0)
{
  if (ok) {
    std::printf("  OK   %-46s got=%.2f\n", name, got);
  } else {
    std::printf("  FAIL %-46s got=%.2f want=%.2f\n", name, got, want);
    ++g_fail;
  }
}

}  // namespace

int main()
{
  using namespace cerberus_chassis_cpp;

  std::printf("=== M1 DeadbandEstimator ===\n");
  {
    DeadbandEstimator::Config c;
    c.deadband_mmps = 110.0;
    c.hold_s = 0.0;            // 每次窗口都允许更新
    DeadbandEstimator est(c);
    auto s0 = est.snapshot();
    check("初始估计 = 配置值", std::abs(s0.left_mmps - 110.0) < 1e-6,
      s0.left_mmps, 110.0);
    // 模拟持续 10 秒：raw=80、实测=75（有转动）→ 估计应向下收敛但不低于 raw
    double t = 0.0;
    for (int i = 0; i < 200; ++i) {
      t += 0.1;
      est.observe(80, 80, 75, 75, true, true, t);
    }
    auto s1 = est.snapshot();
    check("有转动时估计下调", s1.left_mmps < 110.0, s1.left_mmps, 0.0);
    check("估计不低于观测速度", s1.left_mmps >= 75.0 - 1.0, s1.left_mmps, 75.0);
    check("估计受下限保护", s1.left_mmps >= c.min_mmps, s1.left_mmps, c.min_mmps);
    // 全零实测持续 → possible_stall（时间戳必须单调递增；重开窗口用命令突变）
    est.observe(81, 80, 75, 75, true, true, t + 0.1);   // 制造命令突变以重开窗口
    for (int i = 0; i < 100; ++i) {
      t += 0.1;
      est.observe(80, 80, 0, 0, true, true, t);
    }
    check("持续不动标记 possible_stall", est.snapshot().possible_stall);
  }

  std::printf("=== M3 OdomDitherSmoother ===\n");
  {
    OdomDitherSmoother::Config c;
    c.enabled = true;
    OdomDitherSmoother sm(c, 324.0);
    // 非抖振：直通
    auto o = sm.update(100, 100, 100, 100, false, true, 1.0);
    check("非抖振直通 left", std::abs(o.smooth_left - 100.0) < 1e-6,
      o.smooth_left, 100.0);
    check("非抖振直通 v", std::abs(o.smooth_v - 0.1) < 1e-6, o.smooth_v, 0.1);
    // 抖振方波：110/0 交替，窗口平均应接近 55
    OdomDitherSmoother::Config c2;
    c2.enabled = true;
    c2.window_s = 0.35;
    OdomDitherSmoother sm2(c2, 324.0);
    double t = 10.0;
    OdomDitherSmoother::Output last;
    for (int i = 0; i < 100; ++i) {
      const int meas = (i % 2 == 0) ? 110 : 0;
      last = sm2.update(meas, meas, meas, meas, true, true, t);
      t += 0.02;   // 50Hz
    }
    check("方波窗口平均≈55", std::abs(last.smooth_left - 55.0) < 8.0,
      last.smooth_left, 55.0);
    check("平滑值有界 [0,110]", last.smooth_left >= 0.0 && last.smooth_left <= 110.0,
      last.smooth_left, 55.0);
    // 堵转：有目标且实测恒 0 超 stall_timeout
    OdomDitherSmoother::Config c3;
    c3.stall_timeout_s = 0.5;
    OdomDitherSmoother sm3(c3, 324.0);
    OdomDitherSmoother::Output o3;
    double t3 = 20.0;
    for (int i = 0; i < 60; ++i) {
      o3 = sm3.update(0, 0, 110, 110, true, true, t3);
      t3 += 0.02;
    }
    check("堵转标记 stall", o3.stall, o3.stall, 1.0);
    check("堵转时平滑为 0", o3.smooth_left == 0.0, o3.smooth_left, 0.0);

    // 【步 12】有界指令先验：weight=0 不变；一致时向先验靠近；不一致时不混合
    {
      OdomDitherSmoother::Config cp;
      cp.enabled = true;
      cp.window_s = 0.35;
      cp.prior_weight = 0.0;
      OdomDitherSmoother smp(cp, 324.0);
      double tp = 30.0;
      OdomDitherSmoother::Output op;
      for (int i = 0; i < 30; ++i) {
        const int meas = (i % 2 == 0) ? 110 : 0;
        op = smp.update(meas, meas, 80, 80, true, true, tp);
        tp += 0.02;
      }
      check("先验 weight=0 不变", std::abs(op.smooth_left - 55.0) < 10.0,
        op.smooth_left, 55.0);

      OdomDitherSmoother::Config cp2 = cp;
      cp2.prior_weight = 0.1;
      OdomDitherSmoother smp2(cp2, 324.0);
      tp = 30.0;
      OdomDitherSmoother::Output op2;
      for (int i = 0; i < 30; ++i) {
        const int meas = (i % 2 == 0) ? 110 : 0;
        op2 = smp2.update(meas, meas, 80, 80, true, true, tp);
        tp += 0.02;
      }
      check("先验一致时向先验靠近", op2.smooth_left > op.smooth_left,
        op2.smooth_left, op.smooth_left);

      OdomDitherSmoother::Config cp3 = cp;
      cp3.prior_weight = 0.1;
      OdomDitherSmoother smp3(cp3, 324.0);
      tp = 30.0;
      OdomDitherSmoother::Output op3;
      for (int i = 0; i < 30; ++i) {
        const int meas = (i % 2 == 0) ? 110 : 0;
        op3 = smp3.update(meas, meas, 400, 400, true, true, tp);   // 先验偏离大
        tp += 0.02;
      }
      check("先验不一致时不混合", std::abs(op3.smooth_left - op.smooth_left) < 1e-6,
        op3.smooth_left, op.smooth_left);
    }
  }

  std::printf("=== M2a ThermalDitherScheduler ===\n");
  {
    ThermalDitherScheduler::Config c;
    c.enabled = true;
    c.warn_threshold = 10.0;
    c.derate_threshold = 20.0;
    c.limit_threshold = 30.0;
    c.cool_tau_s = 30.0;
    ThermalDitherScheduler th(c);
    // 无脉冲 → 温升应为 0
    auto o0 = th.step(0, 0, 0, 0, true, 12.3, true, 1.0);
    check("无脉冲不产热", o0.thermal_est <= 1e-6, o0.thermal_est, 0.0);
    check("初始状态 OK", o0.thermal_state == "OK");
    // 持续抖振脉冲 → 温升上升、状态升级
    double t = 1.0;
    ThermalDitherScheduler::Output last;
    for (int i = 0; i < 3000; ++i) {
      t += 0.02;
      last = th.step(80, 80, 110, 110, true, 12.3, false, t);
    }
    check("持续脉冲温升 > 0", last.thermal_est > 0.0, last.thermal_est, 0.0);
    check("降额系数 ≤ 1", last.derate_ratio <= 1.0 && last.derate_ratio > 0.0,
      last.derate_ratio, 1.0);
    check("状态为合法枚举",
      last.thermal_state == "OK" || last.thermal_state == "WARN" ||
      last.thermal_state == "DERATE" || last.thermal_state == "LIMIT");
    // 停止脉冲后冷却：温升应下降
    const double peak = th.snapshot().thermal_est;
    double t2 = t;
    for (int i = 0; i < 3000; ++i) {
      t2 += 0.02;
      th.step(0, 0, 0, 0, true, 12.3, true, t2);
    }
    const double cooled = th.snapshot().thermal_est;
    check("停止后冷却下降", cooled < peak, cooled, peak);
  }

  std::printf("=== M2a 步 10 重标（稳态归一 + 降额不动幅值 + 脉冲间隔）===\n");
  {
    ThermalDitherScheduler::Config c;   // 默认阈值 66/90/108，tau=120 → T_ss=120
    c.enabled = true;
    c.shadow = false;
    c.pulse_frames = 8;
    ThermalDitherScheduler th(c);
    ThermalDitherScheduler::Output o45, o150, o200, o300;
    for (int i = 1; i <= 300 * 50; ++i) {
      const double t = i * 0.02;
      const auto o = th.step(80, 80, 110, 110, true, 12.3, false, t);
      if (i == 45 * 50) {o45 = o;}
      if (i == 150 * 50) {o150 = o;}
      if (i == 200 * 50) {o200 = o;}
      o300 = o;
    }
    check("45s 仍 OK（旧阈值此时已 WARN）", o45.thermal_state == "OK",
      o45.thermal_est, 66.0);
    check("150s 进 WARN", o150.thermal_state == "WARN", o150.thermal_est, 66.0);
    check("200s 进 DERATE", o200.thermal_state == "DERATE", o200.thermal_est, 90.0);
    check("300s 温升≈实测 109", std::abs(o300.thermal_est - 109.0) < 8.0,
      o300.thermal_est, 109.0);
    check("300s 才到 LIMIT", o300.thermal_state == "LIMIT", o300.thermal_est, 108.0);
    check("LIMIT 下建议 gap≈15 帧（拉长间隔）",
      o300.pulse_gap_frames >= 12 && o300.pulse_gap_frames <= 18,
      o300.pulse_gap_frames, 15.0);
    // 抖振区间内的目标（|raw| < 死区）不降额：砍幅值会掉进死区 → 轮不转
    const auto o_lo = th.step(80, 80, 80, 80, true, 12.3, false, 300.02);
    check("抖振目标 80 不被降额", o_lo.effective_left == 80, o_lo.effective_left, 80.0);
    // 高速目标按比例降额，但有下限（>= 死区）
    const auto o_hi = th.step(300, 300, 300, 300, false, 12.3, false, 300.04);
    check("300mm/s 降额后不低于死区", o_hi.effective_left >= 110,
      o_hi.effective_left, 110.0);
  }

  std::printf("\n%s\n", g_fail == 0 ? "全部通过" : "有失败项");
  return g_fail == 0 ? 0 : 1;
}
