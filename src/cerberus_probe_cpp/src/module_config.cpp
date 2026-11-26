#include "cerberus_probe_cpp/module_config.hpp"

#include <unistd.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <sstream>

namespace cerberus_probe_cpp
{

namespace fs = std::filesystem;
using json = nlohmann::json;

namespace
{

// 解析 MODULE_ARGS="a:=true b:=false"
void parse_args_line(const std::string & line, ModuleState & st)
{
  const auto eq = line.find("MODULE_ARGS=");
  if (eq == std::string::npos) {
    return;
  }
  std::string val = line.substr(eq + 12);
  // 去掉首尾引号
  if (!val.empty() && val.front() == '"') {
    val.erase(0, 1);
  }
  if (!val.empty() && val.back() == '"') {
    val.pop_back();
  }
  std::istringstream iss(val);
  std::string item;
  while (iss >> item) {
    const auto sep = item.find(":=");
    if (sep == std::string::npos) {
      continue;
    }
    const std::string key = item.substr(0, sep);
    const std::string v = item.substr(sep + 2);
    if (key == "task_mode") {
      if (v == "idle" || v == "follow") {
        st.task_mode = v;
      }
    } else if (v == "true" || v == "false") {
      const bool b = (v == "true");
      if (key == "use_camera") {st.use_camera = b;} else
      if (key == "use_lidar") {st.use_lidar = b;} else
      if (key == "use_vision") {st.use_vision = b;} else
      if (key == "use_navigation") {st.use_navigation = b;} else
      if (key == "follow_force_nav2") {st.follow_force_nav2 = b;}
    }
  }
}

}  // namespace

ModuleState read_module_state(const std::string & path)
{
  ModuleState st;
  std::ifstream f(path);
  if (!f) {
    return st;
  }
  std::string line;
  while (std::getline(f, line)) {
    if (line.rfind("MODULE_ARGS=", 0) == 0) {
      parse_args_line(line, st);
    }
  }
  return st;
}

bool write_module_state(const std::string & path, const ModuleState & st,
  std::string & error)
{
  const fs::path p(path);
  const fs::path dir = p.has_parent_path() ? p.parent_path() : fs::path(".");
  std::error_code ec;
  fs::create_directories(dir, ec);

  auto b2s = [](bool b) {return b ? "true" : "false";};
  const std::string args =
    std::string("use_camera:=") + b2s(st.use_camera) +
    " use_lidar:=" + b2s(st.use_lidar) +
    " use_vision:=" + b2s(st.use_vision) +
    " use_navigation:=" + b2s(st.use_navigation) +
    " task_mode:=" + st.task_mode +
    " follow_force_nav2:=" + b2s(st.follow_force_nav2);

  const fs::path tmp = dir / (".cerberus-modules-" + std::to_string(::getpid()));
  {
    std::ofstream f(tmp, std::ios::trunc);
    if (!f) {
      error = "无法创建临时文件";
      return false;
    }
    f << "MODULE_ARGS=\"" << args << "\"\n";
    f.flush();
    if (!f) {
      error = "写临时文件失败";
      return false;
    }
  }
  fs::permissions(tmp, fs::perms::owner_read | fs::perms::owner_write |
      fs::perms::group_read | fs::perms::others_read, ec);
  fs::rename(tmp, p, ec);
  if (ec) {
    fs::remove(tmp, ec);
    error = "替换配置文件失败：" + ec.message();
    return false;
  }
  return true;
}

bool apply_module_updates(ModuleState & st, const std::string & updates_json,
  std::string & error)
{
  json j;
  try {
    j = json::parse(updates_json);
  } catch (const std::exception &) {
    error = "没有可应用的模块设置";
    return false;
  }
  if (!j.is_object() || j.empty()) {
    error = "没有可应用的模块设置";
    return false;
  }
  for (auto it = j.begin(); it != j.end(); ++it) {
    const std::string & k = it.key();
    if (k == "task_mode") {
      if (!it.value().is_string()) {
        error = "启动模式只支持 idle 或 follow";
        return false;
      }
      const std::string v = it.value().get<std::string>();
      if (v != "idle" && v != "follow") {
        error = "启动模式只支持 idle 或 follow";
        return false;
      }
      st.task_mode = v;
    } else if (k == "use_camera" || k == "use_lidar" || k == "use_vision" ||
      k == "use_navigation" || k == "follow_force_nav2")
    {
      if (!it.value().is_boolean()) {
        error = k + " 必须是布尔值";
        return false;
      }
      const bool b = it.value().get<bool>();
      if (k == "use_camera") {st.use_camera = b;} else
      if (k == "use_lidar") {st.use_lidar = b;} else
      if (k == "use_vision") {st.use_vision = b;} else
      if (k == "use_navigation") {st.use_navigation = b;} else
      {st.follow_force_nav2 = b;}
    } else {
      error = "包含不支持的模块设置";
      return false;
    }
  }
  // 依赖校验：视觉要相机、导航要雷达、跟随要相机+雷达+视觉
  if (st.use_vision && !st.use_camera) {
    error = "视觉依赖相机：请同时开启相机，或关闭视觉";
    return false;
  }
  if (st.use_navigation && !st.use_lidar) {
    error = "导航依赖激光雷达：请同时开启雷达，或关闭导航";
    return false;
  }
  if (st.task_mode == "follow" &&
    !(st.use_camera && st.use_lidar && st.use_vision))
  {
    error = "跟随启动需要相机、雷达、视觉开启";
    return false;
  }
  return true;
}

std::string module_state_json(const ModuleState & st)
{
  return json{
    {"use_camera", st.use_camera},
    {"use_lidar", st.use_lidar},
    {"use_vision", st.use_vision},
    {"use_navigation", st.use_navigation},
    {"task_mode", st.task_mode},
    {"follow_force_nav2", st.follow_force_nav2},
  }.dump();
}

}  // namespace cerberus_probe_cpp
