// 极小工具集：单调时钟与数值格式化。
// 原为 chassis_driver_node.cpp 匿名 namespace 里的自由函数；拆文件后被多个
// 模块共用，因此提到公共头（inline，避免 ODR 冲突）。
#pragma once

#include <chrono>
#include <cstdio>
#include <optional>
#include <string>

namespace cerberus_chassis_cpp
{

inline double mono()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline std::string fmt_double(double v, int prec = 3)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.*f", prec, v);
  return buf;
}

inline std::string fmt_opt(const std::optional<double> & v, int prec = 3)
{
  return v ? fmt_double(*v, prec) : "None";
}

inline std::string fmt_opt_int(const std::optional<int> & v)
{
  return v ? std::to_string(*v) : "None";
}

inline std::string fmt_bool(bool v) {return v ? "True" : "False";}

}  // namespace cerberus_chassis_cpp
