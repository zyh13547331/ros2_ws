#include "cerberus_probe_cpp/map_store.hpp"

#include <algorithm>
#include <cctype>
#include <sys/stat.h>

#include <filesystem>
#include <map>

namespace cerberus_probe_cpp
{

namespace fs = std::filesystem;

bool valid_map_name(const std::string & name)
{
  if (name.empty() || name.size() > 64) {
    return false;
  }
  if (!std::isalnum(static_cast<unsigned char>(name[0]))) {
    return false;
  }
  for (char c : name) {
    const auto u = static_cast<unsigned char>(c);
    if (!std::isalnum(u) && c != '_' && c != '.' && c != '-') {
      return false;
    }
  }
  // 明确拒绝 ".." 片段，虽然 "." 已被上面的规则放行，但连续点要挡住
  return name.find("..") == std::string::npos;
}

std::vector<MapEntry> list_maps(const std::string & maps_dir)
{
  std::vector<MapEntry> out;
  std::error_code ec;
  if (!fs::is_directory(maps_dir, ec)) {
    return out;
  }
  std::map<std::string, MapEntry> by_name;
  for (const auto & de : fs::directory_iterator(maps_dir, ec)) {
    if (ec || !de.is_regular_file(ec)) {
      continue;
    }
    const std::string fn = de.path().filename().string();
    const std::string ext = de.path().extension().string();
    if (ext != ".pgm" && ext != ".yaml" && ext != ".posegraph" && ext != ".data") {
      continue;
    }
    const std::string base = de.path().stem().string();
    auto & rec = by_name[base];
    rec.name = base;
    rec.files.push_back(fn);
    if (ext == ".pgm" || ext == ".yaml") {
      rec.has_grid = true;
    }
    if (ext == ".posegraph") {
      rec.has_posegraph = true;
    }
    {
      // std::filesystem::file_time_type 的 epoch 与 unix time 不同源
      // （libstdc++ 里是 clock_cast 才能转），直接取 count() 会得到
      // 一个荒谬的值。这里用 C 的 stat() 拿真正的 unix mtime。
      struct stat st {};
      if (::stat(de.path().c_str(), &st) == 0) {
        rec.mtime = std::max<int64_t>(rec.mtime, static_cast<int64_t>(st.st_mtime));
      }
    }
  }
  for (auto & kv : by_name) {
    out.push_back(std::move(kv.second));
  }
  std::sort(out.begin(), out.end(),
    [](const MapEntry & a, const MapEntry & b) {return a.mtime > b.mtime;});
  return out;
}

bool delete_map(const std::string & maps_dir, const std::string & name,
  std::vector<std::string> & removed, std::string & error)
{
  if (!valid_map_name(name)) {
    error = "地图名不合法";
    return false;
  }
  std::error_code ec;
  for (const char * ext : {".pgm", ".yaml", ".posegraph", ".data"}) {
    const fs::path p = fs::path(maps_dir) / (name + ext);
    if (fs::is_regular_file(p, ec)) {
      if (!fs::remove(p, ec) || ec) {
        error = "删除失败：" + std::string(ec.message());
        return false;
      }
      removed.push_back(name + ext);
    }
  }
  if (removed.empty()) {
    error = "没有找到地图 " + name + " 的任何文件";
    return false;
  }
  return true;
}

}  // namespace cerberus_probe_cpp
