#include "cerberus_monitor_cpp/sysinfo.hpp"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <sys/statvfs.h>
#include <unistd.h>

#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <thread>

namespace cerberus_monitor_cpp {

bool read_cpu_times(unsigned long long & total, unsigned long long & idle)
{
  std::ifstream f("/proc/stat");
  if (!f) {
    return false;
  }
  std::string line;
  if (!std::getline(f, line)) {
    return false;
  }
  // "cpu  user nice system idle iowait irq softirq steal guest guest_nice"
  std::istringstream iss(line);
  std::string tag;
  iss >> tag;
  if (tag != "cpu") {
    return false;
  }
  unsigned long long v = 0, sum = 0;
  int idx = 0;
  unsigned long long idle_v = 0;
  while (iss >> v) {
    sum += v;
    if (idx == 3 || idx == 4) {   // idle + iowait
      idle_v += v;
    }
    ++idx;
  }
  if (idx < 4) {
    return false;
  }
  total = sum;
  idle = idle_v;
  return true;
}

int read_procs_running()
{
  std::ifstream f("/proc/stat");
  if (!f) {
    return -1;
  }
  std::string line;
  while (std::getline(f, line)) {
    if (line.rfind("procs_running ", 0) == 0) {
      try {
        return std::stoi(line.substr(14));
      } catch (const std::exception &) {
        return -1;
      }
    }
  }
  return -1;
}

double read_temp_c()
{
  std::ifstream f("/sys/class/thermal/thermal_zone0/temp");
  if (!f) {
    return -1.0;
  }
  long milli = 0;
  if (!(f >> milli)) {
    return -1.0;
  }
  return static_cast<double>(milli) / 1000.0;
}

bool read_mem(double & total_mb, double & used_pct)
{
  std::ifstream f("/proc/meminfo");
  if (!f) {
    return false;
  }
  long total_kb = 0, avail_kb = -1;
  std::string line;
  while (std::getline(f, line)) {
    if (line.rfind("MemTotal:", 0) == 0) {
      std::sscanf(line.c_str(), "MemTotal: %ld kB", &total_kb);
    } else if (line.rfind("MemAvailable:", 0) == 0) {
      std::sscanf(line.c_str(), "MemAvailable: %ld kB", &avail_kb);
    }
  }
  if (total_kb <= 0 || avail_kb < 0) {
    return false;
  }
  total_mb = static_cast<double>(total_kb) / 1024.0;
  used_pct = 100.0 * (1.0 - static_cast<double>(avail_kb) / total_kb);
  return true;
}

double read_disk_used_pct()
{
  struct statvfs st {};
  if (statvfs("/", &st) != 0 || st.f_blocks == 0) {
    return -1.0;
  }
  double used = static_cast<double>(st.f_blocks - st.f_bfree);
  return 100.0 * used / static_cast<double>(st.f_blocks);
}

double read_load1()
{
  std::ifstream f("/proc/loadavg");
  if (!f) {
    return -1.0;
  }
  double load = 0.0;
  if (!(f >> load)) {
    return -1.0;
  }
  return load;
}

std::string read_default_iface()
{
  std::ifstream f("/proc/net/route");
  if (!f) {
    return {};
  }
  std::string line;
  std::getline(f, line);        // 表头
  while (std::getline(f, line)) {
    std::istringstream iss(line);
    std::string iface, dest, gw, flags;
    if (!(iss >> iface >> dest >> gw >> flags)) {
      continue;
    }
    // 默认路由 = destination 0.0.0.0 且 RTF_UP|RTF_GATEWAY 置位
    if (dest == "00000000" && flags == "0003") {
      return iface;
    }
  }
  return {};
}

namespace {
std::string ipv4_of(const std::string & want)
{
  struct ifaddrs * ifa = nullptr;
  if (getifaddrs(&ifa) != 0) {
    return {};
  }
  std::string result;
  for (struct ifaddrs * p = ifa; p != nullptr; p = p->ifa_next) {
    if (!p->ifa_addr || p->ifa_addr->sa_family != AF_INET) {
      continue;
    }
    if (!want.empty() && want != p->ifa_name) {
      continue;
    }
    char buf[INET_ADDRSTRLEN] = {0};
    auto * sin = reinterpret_cast<struct sockaddr_in *>(p->ifa_addr);
    if (inet_ntop(AF_INET, &sin->sin_addr, buf, sizeof(buf))) {
      std::string ip(buf);
      // 回环不算"有网"
      if (ip.rfind("127.", 0) != 0) {
        result = ip;
        break;
      }
    }
  }
  freeifaddrs(ifa);
  return result;
}
}  // namespace

std::string read_iface_ip(const std::string & iface)
{
  if (iface.empty()) {
    return {};
  }
  return ipv4_of(iface);
}

std::string read_cellular_ip()
{
  // 4G 拨号后接口叫 wwan0（QMI）或 ppp0（PPP），两种都算蜂窝
  std::string ip = ipv4_of("wwan0");
  if (!ip.empty()) {
    return ip;
  }
  return ipv4_of("ppp0");
}

int cpu_count()
{
  unsigned n = std::thread::hardware_concurrency();
  return n == 0 ? 1 : static_cast<int>(n);
}

}  // namespace cerberus_monitor_cpp
