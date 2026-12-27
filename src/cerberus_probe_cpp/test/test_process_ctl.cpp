// ProcessCtl::systemctl 超时逻辑单测（R24 / SV-5）
//
// 用 PATH 里的假 systemctl 脚本模拟三种情况：
//   1) 正常退出 0            -> stack_active() == true
//   2) 非 0 退出             -> stack_active() == false
//   3) 挂住不返回            -> 到 deadline（8s）被杀，返回 false 而非无限阻塞
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

#include "cerberus_probe_cpp/process_ctl.hpp"

namespace {

int g_fail = 0;

void check(const char * name, bool ok)
{
  if (ok) {
    std::printf("  OK   %s\n", name);
  } else {
    std::printf("  FAIL %s\n", name);
    ++g_fail;
  }
}

// 在 dir 下写一个可执行的假 systemctl 脚本
void write_fake_systemctl(const std::string & dir, const std::string & body)
{
  const std::string path = dir + "/systemctl";
  std::ofstream f(path, std::ios::trunc);
  f << "#!/bin/sh\n" << body << "\n";
  f.close();
  std::filesystem::permissions(
    path,
    std::filesystem::perms::owner_exec | std::filesystem::perms::owner_read |
    std::filesystem::perms::owner_write,
    std::filesystem::perm_options::replace);
}

}  // namespace

int main()
{
  using cerberus_probe_cpp::ProcessCtl;

  std::printf("=== ProcessCtl::systemctl 超时逻辑单测 ===\n");

  const auto tmp = std::filesystem::temp_directory_path() / "cctl_test_bin";
  std::filesystem::create_directories(tmp);
  const std::string old_path = std::getenv("PATH") ? std::getenv("PATH") : "";

  // 测试用 ProcessCtl：unit/ws/script 都随意
  ProcessCtl ctl("cerberus-stack.service", "/tmp", "/tmp/none.sh", false);

  // 1) 正常退出 0 -> stack_active() true
  {
    write_fake_systemctl(tmp.string(), "exit 0");
    setenv("PATH", (tmp.string() + ":" + old_path).c_str(), 1);
    check("systemctl 退出 0 -> stack_active()==true", ctl.stack_active());
  }

  // 2) 非 0 退出 -> stack_active() false
  {
    write_fake_systemctl(tmp.string(), "exit 3");
    setenv("PATH", (tmp.string() + ":" + old_path).c_str(), 1);
    check("systemctl 退出 3 -> stack_active()==false", !ctl.stack_active());
  }

  // 3) 挂住不返回 -> 8s deadline 强杀，且不会比 deadline 久太多
  {
    write_fake_systemctl(tmp.string(), "sleep 30");
    setenv("PATH", (tmp.string() + ":" + old_path).c_str(), 1);
    const auto t0 = std::chrono::steady_clock::now();
    const bool active = ctl.stack_active();
    const double el =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    check("systemctl 挂住 -> 超时返回 false", !active);
    check("超时耗时约 8s（7~12s）", el >= 7.0 && el <= 12.0);
    std::printf("       实测耗时 %.2fs\n", el);
  }

  // 4) 非法 action 直接拒绝，不调用 systemctl
  {
    std::string msg;
    const bool ok = ctl.control_stack("bogus", msg);
    check("非法 action 被拒绝", !ok);
    check("拒绝原因含'不支持'", msg.find("不支持") != std::string::npos);
  }

  // 还原 PATH 并清理
  setenv("PATH", old_path.c_str(), 1);
  std::filesystem::remove_all(tmp);

  std::printf(g_fail == 0 ? "全部通过\n" : "有 %d 项失败\n", g_fail);
  return g_fail == 0 ? 0 : 1;
}
