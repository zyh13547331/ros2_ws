// 运动守卫：三个激光窗口 + 深度非地面点，决定「能不能走」和「走多快」。
//
// 对应 Python 的 _motion_guard / _min_clearance / _scan_fresh /
// _nearest_obstacle_cached 的组合。抽出来的理由是它同时依赖 ScanView、
// 深度帧和参数三样，塞在节点里会让 _tick 长到读不下去。
#pragma once

#include "cerberus_follow_cpp/depth_frame.hpp"
#include "cerberus_follow_cpp/obstacle.hpp"
#include "cerberus_follow_cpp/scan_view.hpp"

namespace cerberus_follow_cpp
{
struct GuardConfig
{
  double safety_arc = 0.436;      // rad（25°）
  double safety_stop = 0.35;      // m
  double max_scan_range = 8.0;
  double scan_timeout = 1.0;
  double slow_margin = 0.50;
  double obstacle_stop = 0.45;
  double obstacle_slow = 0.90;
  double obstacle_interval = 0.10;
  bool obstacle_check = true;
  IsolationFilter isolation;      // 孤立近点过滤（单 beam 不否决整片区域）
  ObstacleConfig obstacle;
};

struct GuardResult
{
  double scale = 1.0;     // 速度比例 0~1
  bool blocked = false;   // true = 必须停车
  bool has_ref = false;   // ref 是否有效
  double ref = 0.0;       // 参考距离（米），用于状态文案
};

class MotionGuard
{
public:
  void configure(const GuardConfig & cfg) {cfg_ = cfg;}
  const GuardConfig & config() const {return cfg_;}

  // 前方最小距离 + 数据新鲜度。已应用孤立点过滤。
  void front_clearance(
    const ScanView & scan, double now, bool & has, double & value,
    bool & fresh) const;

  // 返回 (速度比例, 是否必须停车, 参考距离)。
  //
  // 三个窗口：
  //   正前方 ±safety_arc        -> 硬停（原有行为）
  //   转向方向 ±safety_arc      -> 硬停：人偏到侧前方时车头会转过去
  //   ±2.4*safety_arc(约 ±60°)  -> 侧方余量不足时按比例减速
  // 深度图的非地面点再补一道：雷达平面看不到的椅子/桌腿。
  // 【CT-8】depth_fresh=false 时跳过深度障碍检测（深度流中断后不能用
  // 最后一帧的旧数据永久 SafeStop）。
  GuardResult evaluate(
    const ScanView & scan, const DepthFrame & depth, const Intrinsics & intr,
    const BoxPx * target, double bearing, double now, bool fresh,
    bool depth_fresh = true);

  // 四周（前/左/右/后）最窄的激光余量，判断能否原地旋转。
  bool min_clearance(const ScanView & scan, double & out) const;

  // 重置障碍检测缓存。
  void reset_cache();

private:
  GuardConfig cfg_;
  double obstacle_at_ = 0.0;
  bool obstacle_valid_ = false;
  double obstacle_value_ = 0.0;
};

}  // namespace cerberus_follow_cpp