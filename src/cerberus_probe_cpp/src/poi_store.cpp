#include "cerberus_probe_cpp/poi_store.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>

#include <nlohmann/json.hpp>

#include "cerberus_probe_cpp/map_store.hpp"

namespace cerberus_probe_cpp
{

using json = nlohmann::json;

namespace
{

// 点位文件固定叫这个，跟地图文件同目录
constexpr const char * kPoiFile = "pois.json";

std::string trim(const std::string & s)
{
  const auto not_space = [](unsigned char ch) {return !std::isspace(ch); };
  auto b = std::find_if(s.begin(), s.end(), not_space);
  auto e = std::find_if(s.rbegin(), s.rend(), not_space).base();
  return (b < e) ? std::string(b, e) : std::string();
}

std::string poi_path(const std::string & maps_dir)
{
  return maps_dir + "/" + kPoiFile;
}

// 读整个文件为 JSON 对象；文件缺失返回空对象（不报错）
json read_all(const std::string & path, std::string & error)
{
  std::ifstream in(path);
  if (!in) {
    return json::object();   // 还没建过点位，属正常情况
  }
  try {
    json j;
    in >> j;
    if (!j.is_object()) {
      error = "点位文件格式异常（顶层不是对象）";
      return json::object();
    }
    return j;
  } catch (const std::exception & e) {
    error = std::string("解析点位文件失败：") + e.what();
    return json::object();
  }
}

bool write_all(const std::string & path, const json & j, std::string & error)
{
  // 先写临时文件再 rename：写到一半掉电/被 kill 不会留下半个坏文件
  const std::string tmp = path + ".tmp";
  {
    std::ofstream out(tmp, std::ios::trunc);
    if (!out) {
      error = "无法写入 " + tmp;
      return false;
    }
    out << j.dump(2) << "\n";
    if (!out) {
      error = "写入 " + tmp + " 失败";
      return false;
    }
  }
  std::error_code ec;
  std::filesystem::rename(tmp, path, ec);
  if (ec) {
    error = "替换点位文件失败：" + ec.message();
    return false;
  }
  return true;
}

}  // namespace

bool valid_poi_name(const std::string & name)
{
  const std::string t = trim(name);
  if (t.empty() || t.size() > 32) {
    return false;
  }
  // 只用可见字符，排除会污染语音匹配/JSON 的字符
  for (unsigned char c : t) {
    if (c < 0x20) {
      return false;
    }
    if (c == '"' || c == '\\' || c == ';' || c == '|') {
      return false;
    }
  }
  return true;
}

bool load_pois(
  const std::string & maps_dir, const std::string & map_name,
  std::vector<Poi> & out, std::string & error)
{
  out.clear();
  if (!valid_map_name(map_name)) {
    error = "地图名不合法";
    return false;
  }
  const json all = read_all(poi_path(maps_dir), error);
  if (!error.empty()) {
    return false;
  }
  const auto it = all.find(map_name);
  if (it == all.end() || !it->is_array()) {
    return true;   // 这张地图还没有点位
  }
  for (const auto & jp : *it) {
    if (!jp.is_object()) {
      continue;
    }
    Poi p;
    p.name = jp.value("name", "");
    if (!valid_poi_name(p.name)) {
      continue;
    }
    p.x = jp.value("x", 0.0);
    p.y = jp.value("y", 0.0);
    p.yaw_deg = jp.value("yaw_deg", 0.0);
    if (jp.contains("aliases") && jp["aliases"].is_array()) {
      for (const auto & a : jp["aliases"]) {
        if (a.is_string()) {
          const std::string s = trim(a.get<std::string>());
          if (valid_poi_name(s)) {
            p.aliases.push_back(s);
          }
        }
      }
    }
    out.push_back(std::move(p));
  }
  return true;
}

bool save_pois(
  const std::string & maps_dir, const std::string & map_name,
  const std::vector<Poi> & pois, std::string & error)
{
  if (!valid_map_name(map_name)) {
    error = "地图名不合法";
    return false;
  }
  const std::string path = poi_path(maps_dir);
  json all = read_all(path, error);
  if (!error.empty()) {
    return false;
  }
  json arr = json::array();
  for (const auto & p : pois) {
    json jp{
      {"name", p.name},
      {"x", p.x},
      {"y", p.y},
      {"yaw_deg", p.yaw_deg},
    };
    if (!p.aliases.empty()) {
      jp["aliases"] = p.aliases;
    }
    arr.push_back(std::move(jp));
  }
  all[map_name] = std::move(arr);
  return write_all(path, all, error);
}

const Poi * find_poi(const std::vector<Poi> & pois, const std::string & name)
{
  const std::string t = trim(name);
  if (t.empty()) {
    return nullptr;
  }
  for (const auto & p : pois) {
    if (p.name == t) {
      return &p;
    }
    for (const auto & a : p.aliases) {
      if (a == t) {
        return &p;
      }
    }
  }
  return nullptr;
}

}  // namespace cerberus_probe_cpp