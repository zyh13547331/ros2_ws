#include "cerberus_probe_cpp/process_ctl.hpp"

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <thread>

namespace cerberus_probe_cpp
{

namespace
{
double now_s()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
void sleep_s(double s)
{
  std::this_thread::sleep_for(std::chrono::duration<double>(s));
}

// 建图进程组 id 落盘。
// 为什么要这个文件：建图用 setsid() 起独立进程组，组 id 就是当初的 pid。
// 探针一旦重启，内存里的 mapping_pid_ 就没了，stop_mapping 只能靠
// pgrep_mapping() 去找 mapping.launch.py —— 但 launch 进程可能先死，
// 那时它找不到任何东西，于是 astra_camera / ydlidar / ekf 这些子进程
// 全留成孤儿，占着雷达串口和 USB 相机，下一次建图直接起不来。
// 把 pgid 存下来，重启后重新认领，就能对整组发信号收拾干净。
constexpr const char * kMappingPidFile = "/run/cerberus-mapping.pid";
// 仿真以普通用户运行，/run 不可写；改用 /tmp 下的固定路径。
constexpr const char * kSimMappingPidFile = "/tmp/cerberus-mapping.pid";

const char * mapping_pid_path(bool sim_mode)
{
  return sim_mode ? kSimMappingPidFile : kMappingPidFile;
}

void write_mapping_pid(bool sim_mode, pid_t pgid)
{
  std::ofstream f(mapping_pid_path(sim_mode), std::ios::trunc);
  if (f) {
    f << static_cast<long>(pgid) << "\n";
  }
}

pid_t read_mapping_pid(bool sim_mode)
{
  std::ifstream f(mapping_pid_path(sim_mode));
  long v = -1;
  if (f) {
    f >> v;
  }
  return v > 0 ? static_cast<pid_t>(v) : static_cast<pid_t>(-1);
}

void clear_mapping_pid(bool sim_mode)
{
  std::error_code ec;
  std::filesystem::remove(mapping_pid_path(sim_mode), ec);
}

// 拉起一个不等结果的短命令（双 fork 去僵尸），输出追加到日志。
void spawn_detached(const std::vector<std::string> & argv, const std::string & log_path)
{
  const pid_t pid = ::fork();
  if (pid < 0) {
    return;
  }
  if (pid > 0) {
    int st = 0;
    ::waitpid(pid, &st, 0);
    return;
  }
  ::setsid();
  const pid_t mid = ::fork();
  if (mid != 0) {
    _exit(mid < 0 ? 127 : 0);
  }
  const int fd = ::open(log_path.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
  if (fd >= 0) {
    ::dup2(fd, STDOUT_FILENO);
    ::dup2(fd, STDERR_FILENO);
    ::close(fd);
  }
  std::vector<char *> cargv;
  cargv.reserve(argv.size() + 1);
  for (const auto & a : argv) {
    cargv.push_back(const_cast<char *>(a.c_str()));
  }
  cargv.push_back(nullptr);
  ::execvp(argv[0].c_str(), cargv.data());
  _exit(127);
}
}  // namespace

ProcessCtl::ProcessCtl(
  std::string stack_unit, std::string ws_dir, std::string save_script,
  bool restore_after_stop, bool sim_mode)
: stack_unit_(std::move(stack_unit)), ws_dir_(std::move(ws_dir)),
  save_script_(std::move(save_script)), restore_after_(restore_after_stop),
  sim_mode_(sim_mode)
{
  // 认领上一轮遗留的建图进程组（探针重启后内存句柄丢失的情况）
  const pid_t prev = read_mapping_pid(sim_mode_);
  if (prev > 0) {
    if (::kill(-prev, 0) == 0) {
      mapping_pid_ = prev;
      mapping_args_ = "(探针重启前拉起的建图)";
    } else {
      clear_mapping_pid(sim_mode_);   // 组已经没了，文件是过期的
    }
  }
}

int ProcessCtl::systemctl(
  const std::vector<std::string> & args, int timeout_s, std::string * out_err) const
{
  // 【SV-5】旧实现用 popen + fgets 全阻塞、timeout_s 被 (void) 忽略，且在
  // HTTP 处理线程里调用：systemd 卡住时 HTTP 线程无限阻塞（restart 还是
  // stop+start 两次 90s）。这里改为 fork/exec + poll 读输出 + 轮询
  // waitpid(WNOHANG)，到 deadline 强制 kill，超时返回 -2。
  int pipefd[2];
  if (::pipe(pipefd) != 0) {
    if (out_err) {
      *out_err = std::strerror(errno);
    }
    return -1;
  }
  std::vector<std::string> argv;
  argv.push_back("systemctl");
  for (const auto & a : args) {
    argv.push_back(a);
  }

  const pid_t pid = ::fork();
  if (pid < 0) {
    ::close(pipefd[0]);
    ::close(pipefd[1]);
    if (out_err) {
      *out_err = std::strerror(errno);
    }
    return -1;
  }
  if (pid == 0) {
    ::close(pipefd[0]);
    ::dup2(pipefd[1], STDOUT_FILENO);
    ::dup2(pipefd[1], STDERR_FILENO);
    ::close(pipefd[1]);
    std::vector<char *> cargv;
    cargv.reserve(argv.size() + 1);
    for (auto & a : argv) {
      cargv.push_back(const_cast<char *>(a.c_str()));
    }
    cargv.push_back(nullptr);
    ::execvp("systemctl", cargv.data());
    _exit(127);
  }

  ::close(pipefd[1]);
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::seconds(timeout_s > 0 ? timeout_s : 90);
  std::string out;
  char buf[512];
  int status = 0;
  bool reaped = false;
  bool eof = false;
  while (true) {
    const pid_t r = ::waitpid(pid, &status, WNOHANG);
    if (r == pid) {
      reaped = true;
      break;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      break;
    }
    if (eof) {
      // 【R24 单测发现的真 bug】管道 EOF 后不能直接当超时：
      // systemctl is-active --quiet 不输出任何内容，
      // 旧实现 EOF->break 使 reaped 恒为 false -> 误判超时(-2) ->
      // stack_active() 永远 false。应继续等子进程退出。
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }
    struct pollfd pfd;
    pfd.fd = pipefd[0];
    pfd.events = POLLIN | POLLHUP;
    pfd.revents = 0;
    const int pr = ::poll(&pfd, 1, 50);
    if (pr > 0 && (pfd.revents & (POLLIN | POLLHUP | POLLERR))) {
      const ssize_t n = ::read(pipefd[0], buf, sizeof(buf));
      if (n > 0 && out.size() < 8192) {
        out.append(buf, static_cast<size_t>(n));
      } else if (n <= 0) {
        eof = true;   // 管道 EOF：继续等 waitpid 收尾（不是超时）
      }
    }
  }
  ::close(pipefd[0]);
  if (!reaped) {
    ::kill(pid, SIGKILL);
    ::waitpid(pid, &status, 0);
    if (out_err) {
      *out_err = out;
    }
    return -2;
  }
  if (out_err) {
    *out_err = out;
  }
  return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

bool ProcessCtl::stack_active() const
{
  // 仿真没有 systemd 整机栈：full.launch.py 就是整机栈，probe 随它一起起，
  // probe 活着就视为栈在运行（/health 才会按各模块真实数据判 ok/stale/down）。
  if (sim_mode_) {
    return true;
  }
  return systemctl({"is-active", "--quiet", stack_unit_}, 8) == 0;
}

bool ProcessCtl::ensure_stack_stopped(std::string & reason)
{
  if (!stack_active()) {
    return true;
  }
  systemctl({"stop", stack_unit_}, 90);
  for (int i = 0; i < 30; ++i) {
    if (!stack_active()) {
      // udev 串口节点重新可用还要一瞬，给 launch 里的底盘留点时间
      sleep_s(1.5);
      return true;
    }
    sleep_s(1.0);
  }
  reason = stack_unit_ + " 停止超时，未启动建图（避免抢串口）";
  return false;
}

void ProcessCtl::restore_stack()
{
  systemctl({"start", stack_unit_}, 90);
}

bool ProcessCtl::control_stack(
  const std::string & action, std::string & message)
{
  const bool is_start = (action == "start");
  const bool is_stop = (action == "stop");
  const bool is_restart = (action == "restart");
  if (!is_start && !is_stop && !is_restart) {
    message = "不支持的整机操作";
    return false;
  }
  if (sim_mode_) {
    message = "仿真中整机栈由 full.launch.py / run_demo 管理，不支持从网页启停";
    return false;
  }
  if (mapping_running()) {
    message = "建图正在运行；请先停止建图，再操作整机栈";
    return false;
  }

  // restart 拆成 stop -> start：systemd 的 restart 任务会连带停掉
  // cerberus-probe 自己（probe 与栈没有依赖关系，但 systemd 的 restart
  // 会让本进程在返回前就拿到信号）。分两步走，停下来之后立刻起，
  // 停留窗口只有 systemctl 一次调用的时间。
  if (is_restart) {
    std::string err;
    if (!stack_active()) {
      message = "整机栈当前未运行，无需重启";
      return true;
    }
    if (systemctl({"stop", stack_unit_}, 90, &err) != 0) {
      message = "停止整机栈失败：" + err;
      return false;
    }
    if (systemctl({"start", stack_unit_}, 90, &err) != 0) {
      message = "整机栈已停止，但重新启动失败：" + err;
      return false;
    }
    message = "整机栈已重启，模块设置已生效";
    return true;
  }

  std::string err;
  const int rc = systemctl({action, stack_unit_}, 90, &err);
  if (rc != 0) {
    message = (is_start ? "启动" : "停止") + std::string("整机栈失败：") + err;
    return false;
  }
  message = std::string("整机栈") + (is_start ? "启动" : "停止") + "命令已完成";
  return true;
}

std::vector<int> ProcessCtl::pgrep_mapping() const
{
  std::vector<int> pids;
  // 不能用 "pgrep -f mapping.launch.py"：popen 起的 /bin/sh -c 命令行本身
  // 就含这个字符串，pgrep 会匹配到自己的 shell，导致 mapping_running()
  // 恒为 true。改为遍历 /proc 自查，并排除本进程与自身 cmdline 命中。
  const pid_t self = ::getpid();
  std::error_code ec;
  for (const auto & de : std::filesystem::directory_iterator("/proc", ec)) {
    if (ec) {
      break;
    }
    const std::string name = de.path().filename().string();
    if (name.empty() || !std::isdigit(static_cast<unsigned char>(name[0]))) {
      continue;
    }
    const int pid = std::atoi(name.c_str());
    if (pid == self) {
      continue;
    }
    std::ifstream f("/proc/" + name + "/cmdline", std::ios::binary);
    if (!f) {
      continue;
    }
    std::string cmd((std::istreambuf_iterator<char>(f)),
                    std::istreambuf_iterator<char>());
    // cmdline 用 \0 分隔
    for (char & c : cmd) {
      if (c == '\0') {
        c = ' ';
      }
    }
    if (cmd.find("mapping.launch.py") != std::string::npos ||
      (sim_mode_ && (cmd.find("explore.launch.py") != std::string::npos ||
      cmd.find("frontier_exploration_ros2/frontier_explorer") != std::string::npos ||
      cmd.find("cerberus_explore_cpp/explore_bridge") != std::string::npos)))
    {
      pids.push_back(pid);
    }
  }
  return pids;
}

bool ProcessCtl::mapping_running() const
{
  {
    std::lock_guard<std::mutex> lk(mutex_);
    if (mapping_pid_ > 0) {
      // 用 kill(pid,0) 判断进程组是否还在
      if (::kill(-mapping_pid_, 0) == 0) {
        return true;
      }
    }
  }
  // 探针重启后内存句柄丢失，但 mapping 用了 setsid 会变成孤儿继续跑
  return !pgrep_mapping().empty();
}

std::string ProcessCtl::mapping_args() const
{
  std::lock_guard<std::mutex> lk(mutex_);
  return mapping_args_;
}

bool ProcessCtl::start_mapping(
  const std::string & backend, bool use_task, const std::string & task_mode,
  bool rviz, bool explore, bool do_restore, std::string & message)
{
  // 自主探索要靠 slam 的 /map 喂 Nav2 的 global_costmap；板上没装
  // cartographer_ros，静默改 backend 会让人以为参数没生效。
  if (explore && backend != "slam_toolbox") {
    message = "自主探索只支持 backend:=slam_toolbox"
              "（cartographer_ros 未安装，且需要 slam 的 /map）";
    return false;
  }
  if (sim_mode_) {
    // 仿真：slam_toolbox + Nav2 已经由 full.launch.py 起好；再拉一套
    // mapping.launch.py 会双底盘/双 EKF TF。所以这里只启停 explore_node。
    if (!explore) {
      // full.launch 已经常驻运行 slam_toolbox + Nav2，仿真里没有独立的
      // 建图会话可开；直接告知唯一需要网页启停的是自主探索。
      message = "仿真中 SLAM/Nav2 随 full 栈常驻运行，无需再启动建图；"
                "要验证自主探索请勾选「自主探索」再点开始";
      return false;
    }
    std::error_code ec;
    if (!std::filesystem::is_directory(ws_dir_, ec)) {
      message = "仿真工作目录不存在：" + ws_dir_ + "（检查 probe --ws-dir）";
      return false;
    }
  }
  {
    std::lock_guard<std::mutex> lk(mutex_);
    if (mapping_pid_ > 0 && ::kill(-mapping_pid_, 0) == 0) {
      message = sim_mode_ ? "探索节点已在运行（先停止再重开）" :
        "建图已在运行（先停止再重开）";
      return false;
    }
  }
  if (!pgrep_mapping().empty()) {
    message = sim_mode_ ?
      "检测到已在运行的探索节点，先点\"停止建图\"清理" :
      "检测到已在运行的 mapping.launch.py"
      "（可能是探针重启后的孤儿），先点\"停止建图\"清理";
    return false;
  }

  if (sim_mode_) {
    do_restore = false;
  } else if (do_restore) {
    std::string why;
    if (!ensure_stack_stopped(why)) {
      message = why;
      return false;
    }
  } else if (stack_active()) {
    message = "整机栈 " + stack_unit_ + " 正在运行（占着雷达与 odom TF）；"
              "勾上\"建图后恢复整机栈\"或先手动 systemctl stop";
    return false;
  }

  const std::string log_path = "/tmp/cerberus_mapping.log";
  std::vector<std::string> argv;
  if (sim_mode_) {
    argv = {
      "ros2", "launch", "cerberus_explore_cpp", "explore.launch.py",
      "use_sim_time:=true",
    };
  } else {
    argv = {
      "ros2", "launch", "cerberus_mapping", "mapping.launch.py",
      "backend:=" + backend,
      std::string("use_task:=") + (use_task ? "true" : "false"),
      "task_mode:=" + task_mode,
      std::string("rviz:=") + (rviz ? "true" : "false"),
      std::string("explore:=") + (explore ? "true" : "false"),
    };
  }
  if (sim_mode_) {
    // 探索节点只发 NavigateToPose；Nav2 速度要经 mode_manager 的 waypoint
    // 模式才放行。仿真 full.launch 默认 idle，由网页点「自主探索」启动时
    // 这里先把 mode_manager 切到 waypoint。
    // 异步执行，结果写进建图日志；已处于 waypoint 时是幂等操作。
    spawn_detached(
      {"ros2", "service", "call", "/cerberus/mode/set_mode",
        "cerberus_msgs/srv/SetMode", "{mode: waypoint}"},
      log_path);
  }

  const pid_t pid = ::fork();
  if (pid < 0) {
    if (do_restore) {
      restore_stack();
    }
    message = std::string("启动失败：") + std::strerror(errno);
    return false;
  }
  if (pid == 0) {
    // 子进程：新会话（等价 Python 的 start_new_session）
    ::setsid();
    // 【SV-6】双 fork 避免僵尸：中间进程 fork 出孙进程后立刻退出，
    // 由这里的中间进程被父进程 waitpid 回收，孙进程过继给 init 由它回收。
    const pid_t mid = ::fork();
    if (mid != 0) {
      // 中间进程（或 fork 失败）：fork 失败时 mid<0，同样直接退出
      if (mid < 0) {
        _exit(127);
      }
      _exit(0);
    }
    const int fd = ::open(log_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd >= 0) {
      ::dup2(fd, STDOUT_FILENO);
      ::dup2(fd, STDERR_FILENO);
      ::close(fd);
    }
    if (::chdir(ws_dir_.c_str()) != 0) {
      _exit(127);
    }
    std::vector<char *> cargv;
    cargv.reserve(argv.size() + 1);
    for (auto & a : argv) {
      cargv.push_back(const_cast<char *>(a.c_str()));
    }
    cargv.push_back(nullptr);
    ::execvp("ros2", cargv.data());
    _exit(127);
  }

  // 【SV-6】回收中间子进程，避免残留僵尸（孙进程已过继给 init）
  {
    int st = 0;
    ::waitpid(pid, &st, 0);
  }

  {
    std::lock_guard<std::mutex> lk(mutex_);
    mapping_pid_ = pid;
    std::string args;
    for (size_t i = 3; i < argv.size(); ++i) {
      if (!args.empty()) {
        args += " ";
      }
      args += argv[i];
    }
    mapping_args_ = args;
  }
  write_mapping_pid(sim_mode_, pid);
  if (sim_mode_) {
    message = "仿真自主探索已启动（等待 /map、TF、Nav2 就绪后开始下发边界目标），"
              "日志 /tmp/cerberus_mapping.log";
    return true;
  }
  char buf[320];
  const int wait_s = explore ? 46 : (rviz ? 30 : 24);
  std::snprintf(buf, sizeof(buf),
    "建图启动中（分步上电，约 %ds 后%s），日志 %s%s",
    wait_s, explore ? "开始自主探索" : "出图", log_path.c_str(),
    do_restore ? "；已暂停整机栈，建图结束后自动恢复" : "");
  message = buf;
  return true;
}

bool ProcessCtl::stop_mapping(int restore_flag, std::string & message)
{
  // restore_flag: 1 = 明确要求恢复，0 = 明确不恢复，<0 = 调用方没表态。
  //
  // 【2026-11-27 安全修复】原来 <0 会回落到 restore_after_（默认 true），
  // 于是任何不带 restore_stack 字段的 POST /mapping/stop 都会静默
  // systemctl start cerberus-stack。配合旧的 task_mode:=follow 默认值，
  // 一次误发的请求就能让车自己开走（实测已发生）。
  // 现在没表态一律不拉起：恢复整机栈是"让车重新上电运动"的动作，
  // 必须由调用方明确要求，不能靠默认值。
  // restore_after_（--no-restore-stack）仍是总开关：关掉后任何路径都不拉起。
  const bool do_restore = !sim_mode_ && restore_after_ && restore_flag > 0;

  pid_t pid = -1;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    pid = mapping_pid_;
    mapping_pid_ = -1;
  }

  if (pid <= 0 || ::kill(-pid, 0) != 0) {
    // 内存里没有句柄：可能是探针重启后的孤儿，也可能真没在跑
    const auto orphans = pgrep_mapping();
    if (orphans.empty()) {
      if (do_restore && !stack_active()) {
        sleep_s(3.0);
        restore_stack();
        message = "建图进程已不在；整机栈恢复中";
        return true;
      }
      clear_mapping_pid(sim_mode_);
      message = sim_mode_ ? "当前没有运行中的探索节点" :
        "当前没有由控制台拉起的建图进程";
      return false;
    }
    for (int o : orphans) {
      ::kill(o, SIGINT);
    }
    // 轮询等进程退出（最多 5s），不要固定睡满 5+2 秒：
    // 探针 HTTP 是同步的，网页/反代 10s 超时会被固定 sleep 拖爆。
    for (int i = 0; i < 20 && !pgrep_mapping().empty(); ++i) {
      sleep_s(0.25);
    }
    const auto stubborn = pgrep_mapping();
    for (int o : stubborn) {            // SIGINT 没退干净的补刀
      ::kill(o, SIGKILL);
    }
    if (!stubborn.empty()) {
      sleep_s(0.5);
    }
    clear_mapping_pid(sim_mode_);
    if (sim_mode_) {
      message = "已清理遗留的探索节点（仿真栈保持运行）";
    } else if (do_restore) {
      // 与主路径一致：等雷达驱动自己释放串口再拉整机栈，
      // 否则 stack 里的雷达节点 bind 失败（以前这里靠固定
      // sleep 5+2s 兼顾，改成轮询后必须补回来）。
      sleep_s(3.0);
      restore_stack();
      message = "已清理孤儿建图进程，整机栈恢复中";
    } else {
      message = "已清理孤儿建图进程（整机栈保持停止）";
    }
    return true;
  }

  // 对整组发 SIGINT = 在 launch 终端按 Ctrl+C
  ::kill(-pid, SIGINT);
  for (int i = 0; i < 40; ++i) {
    if (::kill(-pid, 0) != 0) {
      break;
    }
    sleep_s(0.5);
  }
  if (::kill(-pid, 0) == 0) {
    ::kill(-pid, SIGKILL);
    sleep_s(0.5);
  }
  clear_mapping_pid(sim_mode_);
  if (sim_mode_) {
    message = "仿真自主探索已停止（full 栈保持运行）";
    return true;
  }
  // 等雷达驱动自己释放串口再拉整机栈，否则 stack 里的底盘 bind 失败
  sleep_s(3.0);
  if (do_restore) {
    restore_stack();
    message = "建图已停止，整机栈恢复中（定位需 ~30s 收敛；"
              "若刚才在建图，记得先保存地图）";
  } else {
    message = "建图已停止（整机栈保持停止，需要时手动 systemctl start " +
              stack_unit_ + "）";
  }
  return true;
}

bool ProcessCtl::save_map(const std::string & name, std::string & message)
{
  if (name.empty()) {
    message = "地图名不合法（只允许字母数字和 _.-，不能含路径）";
    return false;
  }
  {
    std::lock_guard<std::mutex> lk(mutex_);
    if (save_pid_ > 0 && ::kill(save_pid_, 0) == 0) {
      message = "上一次保存还没结束";
      return false;
    }
  }
  const std::string prefix = ws_dir_ + "/src/cerberus_mapping/maps/" + name;

  const pid_t pid = ::fork();
  if (pid < 0) {
    message = std::string("调用 save_map 失败：") + std::strerror(errno);
    return false;
  }
  if (pid == 0) {
    ::setsid();
    if (::chdir(ws_dir_.c_str()) != 0) {
      _exit(127);
    }
    ::execlp("python3", "python3", save_script_.c_str(), prefix.c_str(), nullptr);
    _exit(127);
  }
  {
    std::lock_guard<std::mutex> lk(mutex_);
    save_pid_ = pid;
    save_log_.clear();
    save_at_ = now_s();
  }
  message = "保存已开始（栅格图 + posegraph），稍后查 /status";
  return true;
}

SaveState ProcessCtl::save_state() const
{
  std::lock_guard<std::mutex> lk(mutex_);
  SaveState st;
  if (save_pid_ <= 0) {
    st.running = false;
    st.code = -1;
    st.log.clear();
    st.age = -1.0;
    return st;
  }
  int status = 0;
  const pid_t r = ::waitpid(save_pid_, &status, WNOHANG);
  if (r == 0) {
    st.running = true;
    st.code = -1;
  } else {
    st.running = false;
    st.code = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
  }
  st.log = save_log_;
  st.age = (save_at_ > 0.0) ? (now_s() - save_at_) : -1.0;
  return st;
}

// ---------------------------------------------------------------------------
// 语音节点独立启停
//
// 为什么不用 systemd 单开一个 unit：
//   cerberus-stack 是整体 unit，语音在里面只是一个 launch action。
//   要单独控它就得新建 cerberus-voice.service，但那会带来新的状态同步
//   问题（栈停时 unit 还在、栈起时两份语音冲突）。用 fork+exec 拉起
//   ros2 launch、并对【进程组】发信号，实现简单且不会与栈冲突 ——
//   每次开语音前都检查一次，发现栈里已经有语音就不重复起。
//
// 为什么 setsid：让语音成为独立进程组，probe 重启/崩溃不会连带杀掉它，
// 同时也让 stop_voice 能一条 kill(-pgid) 收干净 launch + 子节点。
// ---------------------------------------------------------------------------

namespace
{
// 找 voice_control_node 的 pid（遍历 /proc 自查，不用 popen pgrep）。
//
// 不能用 `pgrep -f voice_control_node`：popen 起的 /bin/sh -c 命令行
// 自身就包含这个字符串，会把 shell 也匹配进来（本仓库已经踩过一次
// 同类问题，见 pgrep_mapping 的注释）。
std::vector<int> find_voice_pids(pid_t self)
{
  std::vector<int> pids;
  std::error_code ec;
  for (const auto & de : std::filesystem::directory_iterator("/proc", ec)) {
    if (ec) {
      break;
    }
    const std::string name = de.path().filename().string();
    if (name.empty() || !std::isdigit(static_cast<unsigned char>(name[0]))) {
      continue;
    }
    const int pid = std::atoi(name.c_str());
    if (pid == self) {
      continue;
    }
    std::ifstream f("/proc/" + name + "/cmdline", std::ios::binary);
    if (!f) {
      continue;
    }
    std::string cmd((std::istreambuf_iterator<char>(f)),
                    std::istreambuf_iterator<char>());
    for (char & c : cmd) {
      if (c == '\0') {
        c = ' ';
      }
    }
    // 精确到可执行文件名，避免匹配到本函数的注释/命令行
    if (cmd.find("voice_control_node") != std::string::npos &&
      cmd.find("/proc/") == std::string::npos)
    {
      pids.push_back(pid);
    }
  }
  return pids;
}
}  // namespace

bool ProcessCtl::voice_running() const
{
  // 先看自己拉起的进程组，再兜底扫 /proc（探针重启后内存句柄会丢）
  {
    std::lock_guard<std::mutex> lk(voice_mutex_);
    if (voice_pid_ > 0 && ::kill(-voice_pid_, 0) == 0) {
      return true;
    }
  }
  return !find_voice_pids(::getpid()).empty();
}

pid_t ProcessCtl::voice_pid() const
{
  std::lock_guard<std::mutex> lk(voice_mutex_);
  return voice_pid_;
}

bool ProcessCtl::start_voice(std::string & message)
{
  if (sim_mode_) {
    // 真实语音需要麦克风/ALSA，属底层硬件限制；仿真由 sim_voice_text 常驻替身
    message = "仿真中语音由 sim_voice_text 替身常驻运行（无麦克风/扬声器），无需启停";
    return false;
  }
  // 幂等：已经在跑就直接返回成功，不报错。
  // 这很重要 —— 网页上点两次、或者栈里本来就带 use_voice:=true，
  // 都不该变成「启动失败」。
  if (voice_running()) {
    message = "语音已在运行，无需重复启动";
    return true;
  }

  // 语音依赖 mode_manager 的 set_mode 服务（喊「跟随」要切模式）。
  // 但栈没起时也能拉起节点本身（它只是收不到服务，日志会报错）；
  // 这里仍允许启动，因为用户可能只想用「念话」播报功能。
  const bool stack = stack_active();

  std::vector<std::string> argv = {
    "ros2", "launch", "cerberus_voice_cpp", "voice.launch.py",
  };

  const std::string log_path = "/tmp/cerberus-voice.log";
  const pid_t pid = ::fork();
  if (pid < 0) {
    message = std::string("启动语音失败：") + std::strerror(errno);
    return false;
  }
  if (pid == 0) {
    ::setsid();
    // 【SV-6】双 fork 避免僵尸：中间进程退出，孙进程继承同一进程组(pgid=pid)，
    // 父进程 waitpid 回收中间进程，孙进程过继给 init 回收。
    const pid_t mid = ::fork();
    if (mid != 0) {
      if (mid < 0) {
        _exit(127);
      }
      _exit(0);
    }
    const int fd = ::open(log_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd >= 0) {
      ::dup2(fd, STDOUT_FILENO);
      ::dup2(fd, STDERR_FILENO);
      ::close(fd);
    }
    if (::chdir(ws_dir_.c_str()) != 0) {
      _exit(127);
    }
    std::vector<char *> cargv;
    cargv.reserve(argv.size() + 1);
    for (auto & a : argv) {
      cargv.push_back(const_cast<char *>(a.c_str()));
    }
    cargv.push_back(nullptr);
    ::execvp("ros2", cargv.data());
    _exit(127);
  }

  // 【SV-6】回收中间子进程（孙进程已过继给 init）
  {
    int st = 0;
    ::waitpid(pid, &st, 0);
  }

  {
    std::lock_guard<std::mutex> lk(voice_mutex_);
    voice_pid_ = pid;
  }

  // 等一会儿确认真的起来了：进程 fork 成功不代表节点能起
  // （缺模型文件、ALSA 被占都会秒退）。这比让用户自己去看日志友好。
  sleep_s(4.0);
  if (::kill(-pid, 0) != 0 && ::kill(pid, 0) != 0) {
    message = "语音启动后立刻退出了，请查看 /tmp/cerberus-voice.log"
              "（常见原因：麦克风被占用、模型文件缺失）";
    return false;
  }

  char buf[256];
  std::snprintf(buf, sizeof(buf),
    "语音已启动（约 3~5s 后可喊唤醒词），日志 %s%s",
    log_path.c_str(), stack ? "" : "；注意整机栈未运行，切换模式的指令会失败");
  message = buf;
  return true;
}

bool ProcessCtl::stop_voice(std::string & message)
{
  if (sim_mode_) {
    message = "仿真中语音由 sim_voice_text 替身常驻运行（无麦克风/扬声器），无需启停";
    return false;
  }
  std::vector<int> pids = find_voice_pids(::getpid());
  bool did = false;
  // 先按进程组杀（能一次收掉 launch + 子节点）
  {
    std::lock_guard<std::mutex> lk(voice_mutex_);
    if (voice_pid_ > 0) {
      if (::kill(-voice_pid_, SIGTERM) == 0) {
        did = true;
      }
      voice_pid_ = -1;
    }
  }
  for (int p : pids) {
    if (::kill(p, SIGTERM) == 0) {
      did = true;
    }
  }
  if (!did) {
    message = "语音本来就没在运行";
    return true;
  }
  // 给 launch 一点时间优雅退出（它会转发 SIGTERM 给子节点）
  sleep_s(2.0);
  // 仍然活着的强制收（ALSA 采集线程有时不响应 TERM）
  for (int p : find_voice_pids(::getpid())) {
    ::kill(p, SIGKILL);
  }
  {
    std::lock_guard<std::mutex> lk(voice_mutex_);
    if (voice_pid_ > 0) {
      ::kill(-voice_pid_, SIGKILL);
      voice_pid_ = -1;
    }
  }
  message = "语音已停止";
  return true;
}

}  // namespace cerberus_probe_cpp
