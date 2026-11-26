// 丢目标后的搜索策略：往哪边转、转多快、什么时候放弃。
//
// 对应 Python 的 _pick_search_direction / _search_rate + _search_rotate 里
// 的计时与预算部分。状态机本体（是否真的发速度）留在节点，
// 这里只管「纯决策」，因为决策部分全是数学，值得单独测。
#pragma once

namespace cerberus_follow_cpp
{
struct SearchConfig
{
  bool enabled = true;
  double angular = 0.35;        // rad/s 基础上限
  double duration = 20.0;       // s 累计
  double direction = 1.0;       // ±1，无线索时兜底
  double clearance = 0.25;      // m
  bool follow_bearing = true;
  double bearing_gain = 1.0;
  double restart_delay = 5.0;   // s，0 = 不自动重试
  double max_angular = 0.80;    // rad/s，最终夹取上限
};

class SearchPlanner
{
public:
  void configure(const SearchConfig & cfg) {cfg_ = cfg;}
  const SearchConfig & config() const {return cfg_;}

  // 丢失瞬间决定往哪边转：+1 左 / -1 右。
  //
  // 相机半 FOV 只有 30.6°，人在 1.2m 处横向可见半宽 0.71m，
  // 1.2m/s 侧移 0.6s 就出画。出画前最后的 bearing 和它的变化率
  // 就是「人往哪边走了」的完整信息。优先级：
  //   1. bearing 变化率（人正在往那边侧移）—— 最能反映趋势
  //   2. 最后看到的 bearing 符号（人从哪边出画的）
  //   3. direction 常量（没有任何线索时的兜底，旧行为）
  double pick_direction(double bearing_rate, bool has_last_bearing,
    double last_bearing) const;

  // 搜索时的角速度（rad/s，带符号）。
  //
  // 可以放心用比跟随更大的值：原地旋转时 v=0，左右轮速 = ±w*track/2，
  // 不受「边前进边转向导致某侧轮饱和」的限制，物理上限是 4.739 rad/s。
  // 仍夹在 max_angular 以内，与 mode_manager 的限幅保持一致。
  double rate(double bearing_rate, double dir_used) const;

  // 开始一轮搜索，返回本轮方向。
  double begin(double bearing_rate, bool has_last_bearing, double last_bearing);

  // 累计「真正在转」的时间（被挡住/雷达过期时调用方不调用本函数）。
  void accrue(double now);

  // 本轮已累计的旋转时长。
  double elapsed() const {return elapsed_;}

  // 一轮是否已走完预算。
  bool exhausted() const {return elapsed_ > cfg_.duration;}

  // 冷却后是否可以自动再来一轮。
  bool should_restart(double now) const;

  bool active() const {return started_;}
  void stop() {started_ = false; elapsed_ = 0.0; last_ = 0.0; dir_used_ = 0.0;}
  double dir_used() const {return dir_used_;}

private:
  SearchConfig cfg_;
  bool started_ = false;
  double started_at_ = 0.0;
  double elapsed_ = 0.0;
  double last_ = 0.0;
  double dir_used_ = 0.0;
};

}  // namespace cerberus_follow_cpp