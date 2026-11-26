// 整机模块设置（use_camera/lidar/vision/navigation/task_mode/...）的读写与校验。
// 1:1 移植自 ros_probe.py 的 module_state / _write_module_state / set_modules。
// 落盘格式：/etc/default/cerberus-modules 里的 MODULE_ARGS="a:=true b:=false ..."
#pragma once

#include <map>
#include <string>

namespace cerberus_probe_cpp
{

struct ModuleState
{
  bool use_camera = true;
  bool use_lidar = true;
  bool use_vision = true;
  bool use_navigation = true;
  std::string task_mode = "idle";
  bool follow_force_nav2 = true;
};

// 读取（文件缺失/损坏时用默认值）
ModuleState read_module_state(const std::string & path);

// 原子写入（先写临时文件再 rename），保持 0644
bool write_module_state(const std::string & path, const ModuleState & st,
  std::string & error);

// 把 JSON 里的部分字段合并进 st 并做依赖校验。
// updates 只允许 ModuleState 里已有的键；校验失败返回 false 并给出原因。
bool apply_module_updates(ModuleState & st, const std::string & updates_json,
  std::string & error);

// 序列化成前端用的 JSON
std::string module_state_json(const ModuleState & st);

}  // namespace cerberus_probe_cpp
