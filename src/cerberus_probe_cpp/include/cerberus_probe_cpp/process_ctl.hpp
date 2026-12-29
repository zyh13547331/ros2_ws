// systemd 整机栈互斥 + 建图进程 + 地图保存进程。
// 1:1 移植自 ros_probe.py 的 _systemctl/stack_active/_ensure_stack_stopped/
// _restore_stack/start_mapping/stop_mapping/mapping_running/_pgrep_mapping/
// save_map/save_state。
//
// 设计要点（都是踩过的坑）：
//  * 建图要占同一个雷达串口和 odom->base TF，起建图前必须停整机栈，
//    停建图后恢复，否则双进程抢串口 / 双 TF 发布者。
//  * 建图进程用 setsid 起独立进程组，stop 时对整组发 SIGINT，
//    等价于在 launch 终端按 Ctrl+C，让 ros2 launch 自己优雅收尾。
//  * 探针重启后内存句柄丢失，但建图进程还在跑（孤儿）：必须用 pgrep 实查，
//    否则 UI 显示"未运行"而雷达还被占着。
#pragma once

#include <sys/types.h>

#include <mutex>
#include <string>
#include <vector>

namespace cerberus_probe_cpp
{

struct SaveState
{
  bool running = false;
  int code = -1;          // -1 表示还没跑过
  std::string log;
  double age = -1.0;
};

class ProcessCtl
{
public:
  ProcessCtl(std::string stack_unit, std::string ws_dir,
    std::string save_script, bool restore_after_stop, bool sim_mode = false);

  bool sim_mode() const {return sim_mode_;}

  // ---- systemd 整机栈 ----
  bool stack_active() const;
  bool control_stack(const std::string & action, std::string & message);
  bool ensure_stack_stopped(std::string & reason);
  void restore_stack();

  // ---- 建图进程 ----
  // explore=true 时额外拉起 Nav2 与 frontier 探索节点（自主建图）。
  bool start_mapping(const std::string & backend, bool use_task,
    const std::string & task_mode, bool rviz, bool explore, bool restore_stack,
    std::string & message);
  bool stop_mapping(int restore_stack /*-1=沿用上次*/, std::string & message);
  bool mapping_running() const;
  std::string mapping_args() const;

  // ---- 地图保存 ----
  bool save_map(const std::string & name, std::string & message);
  SaveState save_state() const;

  // ---- 语音节点（可独立启停）----
  //
  // 为什么不走 cerberus-stack 重启：
  //   1) 整栈重启要 40~60s 分步上电（相机/雷达/导航逐级），
  //      而语音只依赖 mode_manager 的服务，单独拉起 3~5s 就可用；
  //   2) 开关语音是「随时想用」的操作，不能每次都把车弄断连；
  //   3) 语音常驻 12.4% CPU / 345MB，不用时确实该关，
  //      所以默认 false 是对的，缺的是「网页能随时开」这个入口。
  //
  // 实现用 fork+exec ros2 launch，与本进程解耦（setsid），
  // probe 重启不会连带杀掉语音。
  bool start_voice(std::string & message);
  bool stop_voice(std::string & message);
  bool voice_running() const;
  pid_t voice_pid() const;

private:
  std::vector<int> pgrep_mapping() const;
  int systemctl(const std::vector<std::string> & args, int timeout_s,
    std::string * out_err = nullptr) const;

  std::string stack_unit_;
  std::string ws_dir_;
  std::string save_script_;
  bool restore_after_ = true;
  // 仿真模式（--sim）：full.launch.py 已经起完整个 slam + Nav2 栈，
  // 没有 systemd 整机栈、也不能再拉一套 mapping.launch.py（会双底盘/双 TF）。
  // 此时 /mapping/start 只负责在现有栈上启停 explore_node。
  bool sim_mode_ = false;

  mutable std::mutex mutex_;
  pid_t mapping_pid_ = -1;          // 本进程拉起的建图（进程组 id）
  std::string mapping_args_;

  pid_t save_pid_ = -1;
  std::string save_log_;
  double save_at_ = 0.0;

  // 语音进程组（setsid 后的 pgid == pid）
  mutable std::mutex voice_mutex_;
  pid_t voice_pid_ = -1;
};

}  // namespace cerberus_probe_cpp
