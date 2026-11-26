// 已存地图文件的枚举与删除。
// 1:1 移植自 ros_probe.py 的 list_maps / delete_map / NAME_RE 校验。
// 安全：name 只允许文件名（字母数字 + _.-），杜绝路径穿越。
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace cerberus_probe_cpp
{

struct MapEntry
{
  std::string name;
  std::vector<std::string> files;
  bool has_grid = false;
  bool has_posegraph = false;
  int64_t mtime = 0;
};

// 地图名是否合法（不能含路径分隔符、不能以 . 开头）
bool valid_map_name(const std::string & name);

// 枚举 maps 目录下的 <name>.{pgm,yaml,posegraph,data}，按 mtime 降序
std::vector<MapEntry> list_maps(const std::string & maps_dir);

// 删除一套文件；返回删除的文件名列表，失败返回 false 并填 error
bool delete_map(const std::string & maps_dir, const std::string & name,
  std::vector<std::string> & removed, std::string & error);

}  // namespace cerberus_probe_cpp
