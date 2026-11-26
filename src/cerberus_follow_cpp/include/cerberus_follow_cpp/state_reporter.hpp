// 跟随状态机：状态字、blocked 升级、测距来源统计。
//
// 单独拆出来的原因：状态字是给监控面板和现场人看的唯一窗口，
// 它的语义（什么情况算 blocked、什么情况升级 safe_stop）比控速本身
// 更容易被误解，集中在一处才好逐条解释。
#pragma once

#include <string>

namespace cerberus_follow_cpp
{
// 跟随状态。用枚举而不是字符串常量，避免拼错（拼错的字符串不会报错，
// 只会让面板上一个状态永远不亮）。
enum class FollowState
{
  Idle,              // 模式不是 follow
  NoCamera,          // 等 camera_info
  Searching,         // 还没看到过有效目标
  SearchingPerson,   // 丢目标后在原地旋转找人
  Following,         // 正常跟随
  Uncertain,         // 检测年龄偏大，降速保持朝向
  Blocked,           // 近障停车
  SafeStop,          // 近障持续过久，停车持续监测
  NoScan,            // 雷达数据过期
  NoTf,              // 拿不到地图变换（仅 Nav2 模式）
  NoLocalization,    // 拿不到 global -> base TF（仅 Nav2 模式）
  WaitingNav2,       // 等 Nav2 action server
  TargetLost,        // 丢目标且搜索已结束
  TargetStale,       // 检测超时，已停车
  Rejected,          // 测距超范围，丢弃
};

const char * to_string(FollowState s);

class StateReporter
{
public:
  // 状态变化时返回 true（调用方据此立刻发一条状态消息）。
  // detail 无论如何都会更新 —— 面板要看到每帧的实时数据，
  // 但只有状态本身变了才需要立刻推送。
  bool set(FollowState s, const std::string & detail);

  FollowState state() const {return state_;}
  const std::string & detail() const {return detail_;}

  // blocked 持续超过 hold 秒后升级为 safe_stop。
  //
  // 持续近距离障碍说明不是单帧噪声，此时不应继续尝试绕行；
  // 障碍解除（进入非 blocked 分支）后自动复位。
  // 返回值：true = 已升级为 safe_stop。
  bool blocked_persist(double now, double hold, double & held);

  // 离开 blocked 分支时复位计时。
  void clear_blocked() {blocked_since_ = -1.0;}

  // 测距来源计数（每 30s 上报一次，现场判断「深度到底工不工作」）。
  void count_source(const char * name);
  // 到期则返回 true 并清零计数；share 为深度占比 0~1。
  bool take_source_report(double now, double & share, int & depth_n, int & ground_n);

private:
  FollowState state_ = FollowState::Idle;
  std::string detail_ = "等模式切换";
  double blocked_since_ = -1.0;
  int depth_count_ = 0;
  int ground_count_ = 0;
  double report_at_ = 0.0;
};

}  // namespace cerberus_follow_cpp