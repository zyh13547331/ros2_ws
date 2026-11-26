// 设备健康度采样：/proc 与 /sys 的薄封装。
// 对应 Python 版 remote_bridge.py 顶部的 _read_* 一组辅助函数。
#pragma once

#include <string>
#include <utility>

namespace cerberus_monitor_cpp {

// 返回 (总 jiffies, 空闲 jiffies)；读取失败返回 false
bool read_cpu_times(unsigned long long & total, unsigned long long & idle);
int read_procs_running();
double read_temp_c();                       // 读不到返回 0
bool read_meminfo(double & total_mb, double & used_pct);
double read_disk_used_pct();                // 读不到返回 -1
double read_load1();                        // 读不到返回 -1
// (总内存MB, 已用百分比)；失败返回 false
bool read_mem(double & total_mb, double & used_pct);

// 默认路由所在网卡名；没有默认路由返回空串
std::string read_default_iface();
// 指定网卡的 IPv4；失败返回空串
std::string read_iface_ip(const std::string & iface);
// 蜂窝网卡（wwan0/ppp0）的 IPv4；没有返回空串
std::string read_cellular_ip();
int cpu_count();

}  // namespace cerberus_monitor_cpp
