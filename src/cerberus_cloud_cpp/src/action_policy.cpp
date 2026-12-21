#include "cerberus_cloud_cpp/action_policy.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace cerberus_cloud_cpp
{
namespace
{
using json = nlohmann::json;

std::string trim(const std::string & s)
{
  const auto b = s.find_first_not_of(" \t\r\n");
  if (b == std::string::npos) {
    return {};
  }
  const auto e = s.find_last_not_of(" \t\r\n");
  return s.substr(b, e - b + 1);
}

std::string lower(std::string s)
{
  std::transform(
    s.begin(), s.end(), s.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return s;
}


// 解析 map_server yaml 的 resolution/origin，和 PGM header 的宽高，得到图幅边界。
// 解析失败不算错误：只意味着跳过“坐标必须在图内”的校验。
void parse_bounds(const std::filesystem::path & yaml, MapInfo & info)
{
  std::ifstream in(yaml);
  if (!in) {
    return;
  }
  double resolution = 0.0;
  double ox = 0.0;
  double oy = 0.0;
  std::string line;
  while (std::getline(in, line)) {
    const auto hash = line.find('#');
    if (hash != std::string::npos) {
      line = line.substr(0, hash);
    }
    const auto colon = line.find(':');
    if (colon == std::string::npos) {
      continue;
    }
    const std::string key = trim(line.substr(0, colon));
    const std::string value = trim(line.substr(colon + 1));
    if (key == "resolution") {
      resolution = std::atof(value.c_str());
    } else if (key == "origin") {
      std::string v = value;
      if (!v.empty() && v.front() == '[') {
        v.erase(v.begin());
      }
      if (!v.empty() && v.back() == ']') {
        v.pop_back();
      }
      std::replace(v.begin(), v.end(), ',', ' ');
      std::istringstream ss(v);
      ss >> ox >> oy;
    }
  }
  if (resolution <= 0.0) {
    return;
  }

  // PGM 头通常是 P5 + 可选注释 + 宽 高 + maxval。
  std::filesystem::path pgm = yaml;
  pgm.replace_extension(".pgm");
  std::ifstream pin(pgm, std::ios::binary);
  if (!pin) {
    return;
  }
  std::string magic;
  pin >> magic;
  if (magic != "P5") {
    return;
  }
  int width = 0;
  int height = 0;
  std::string token;
  while (pin >> token) {
    if (!token.empty() && token[0] == '#') {
      std::string rest;
      std::getline(pin, rest);
      continue;
    }
    width = std::atoi(token.c_str());
    break;
  }
  while (pin >> token) {
    if (!token.empty() && token[0] == '#') {
      std::string rest;
      std::getline(pin, rest);
      continue;
    }
    height = std::atoi(token.c_str());
    break;
  }
  if (width <= 0 || height <= 0) {
    return;
  }
  info.have_bounds = true;
  info.min_x = ox;
  info.min_y = oy;
  info.max_x = ox + width * resolution;
  info.max_y = oy + height * resolution;
}

void load_pois(const std::filesystem::path & maps_dir, MapInfo & info)
{
  std::ifstream in(maps_dir / "pois.json");
  if (!in) {
    return;
  }
  try {
    json all;
    in >> all;
    if (!all.is_object()) {
      return;
    }
    for (auto it = all.begin(); it != all.end(); ++it) {
      if (!it.value().is_array()) {
        continue;
      }
      const std::string map = it.key();
      for (const auto & jp : it.value()) {
        if (!jp.is_object()) {
          continue;
        }
        PoiEntry e;
        e.map = map;
        e.name = jp.value("name", "");
        e.x = jp.value("x", 0.0);
        e.y = jp.value("y", 0.0);
        if (jp.contains("aliases") && jp["aliases"].is_array()) {
          for (const auto & a : jp["aliases"]) {
            if (a.is_string()) {
              const auto s = trim(a.get<std::string>());
              if (!s.empty()) {
                e.aliases.push_back(s);
              }
            }
          }
        }
        if (!e.name.empty()) {
          info.pois.push_back(std::move(e));
        }
      }
    }
  } catch (const std::exception &) {
    // 坏文件等同没有点位；真正导航时 remote_bridge 会再报错
  }
}

}  // namespace

MapInfo load_map_info(const std::string & maps_dir)
{
  MapInfo info;
  info.maps_dir = maps_dir;
  namespace fs = std::filesystem;
  std::error_code ec;
  if (!fs::is_directory(maps_dir, ec)) {
    return info;
  }

  // 默认地图：取 mtime 最新的 yaml（与 remote_bridge 的“最新地图”约定一致）
  std::string newest;
  std::filesystem::file_time_type newest_time{};
  for (const auto & de : fs::directory_iterator(maps_dir, ec)) {
    if (ec || !de.is_regular_file(ec)) {
      continue;
    }
    if (de.path().extension() != ".yaml") {
      continue;
    }
    std::error_code tec;
    const auto mt = fs::last_write_time(de.path(), tec);
    if (!tec && (newest.empty() || mt > newest_time)) {
      newest = de.path().stem().string();
      newest_time = mt;
    }
  }
  info.default_map = newest;
  if (!newest.empty()) {
    parse_bounds(std::filesystem::path(maps_dir) / (newest + ".yaml"), info);
  }
  load_pois(std::filesystem::path(maps_dir), info);
  return info;
}

ActionDecision evaluate_action(
  const json & action,
  const PolicyContext & ctx,
  const MapInfo & maps,
  bool confirm_required,
  double confirm_distance_m)
{
  ActionDecision d;
  if (!action.is_object()) {
    d.reject_reason = "action 不是对象";
    return d;
  }
  d.command_type = trim(action.value("command_type", ""));
  d.silent = action.value("silent", false);
  if (action.contains("priority") && action["priority"].is_number()) {
    d.priority = action["priority"].get<int>();
  }
  const json args = action.contains("args") && action["args"].is_object() ?
    action["args"] : json::object();

  static const std::vector<std::string> kAllowed = {
    "nav.goto_poi", "nav.goto_indoor", "nav.cancel",
    "follow.start", "follow.stop",
    "mode.set", "mode.get", "telemetry.get", "voice.say",
  };
  if (std::find(kAllowed.begin(), kAllowed.end(), d.command_type) == kAllowed.end()) {
    d.reject_reason = "命令不在语音白名单：" + d.command_type;
    return d;
  }
  if (ctx.estop && d.command_type != "nav.cancel" &&
    d.command_type != "voice.say" &&
    !(d.command_type == "mode.set" && args.value("mode", "") == "idle"))
  {
    d.reject_reason = "急停锁存中，只允许取消导航/切空闲/播报";
    return d;
  }

  if (d.command_type == "nav.goto_poi") {
    // 云端可能用 args.name 或 args.poi，两种都接受
    std::string name = trim(args.value("name", ""));
    if (name.empty()) {
      name = trim(args.value("poi", ""));
    }
    if (name.empty()) {
      d.reject_reason = "nav.goto_poi 缺少 name/poi";
      return d;
    }
    const PoiEntry * hit = nullptr;
    for (const auto & p : maps.pois) {
      if (p.name == name ||
        std::find(p.aliases.begin(), p.aliases.end(), name) != p.aliases.end())
      {
        hit = &p;
        break;
      }
    }
    if (hit == nullptr) {
      d.reject_reason = "点位不存在：" + name;
      return d;
    }
    d.poi_name = hit->name;
    d.payload["name"] = hit->name;
    if (!hit->map.empty()) {
      d.payload["map"] = hit->map;
    }
    if (ctx.have_pose) {
      d.distance_m = std::hypot(hit->x - ctx.x, hit->y - ctx.y);
    }
  } else if (d.command_type == "nav.goto_indoor") {
    if (!args.contains("x") || !args.contains("y") ||
      !args["x"].is_number() || !args["y"].is_number())
    {
      d.reject_reason = "nav.goto_indoor 需要数字 x/y";
      return d;
    }
    d.payload["x"] = args["x"].get<double>();
    d.payload["y"] = args["y"].get<double>();
    d.payload["frame_id"] = args.value("frame_id", "map");
    if (args.contains("yaw")) {
      d.payload["yaw"] = args["yaw"];
    }
    if (args.contains("yaw_deg")) {
      d.payload["yaw_deg"] = args["yaw_deg"];
    }
    if (maps.have_bounds) {
      const double x = d.payload["x"].get<double>();
      const double y = d.payload["y"].get<double>();
      if (x < maps.min_x || x > maps.max_x || y < maps.min_y || y > maps.max_y) {
        d.reject_reason = "导航坐标超出地图范围";
        return d;
      }
    }
    if (ctx.have_pose) {
      d.distance_m = std::hypot(
        d.payload["x"].get<double>() - ctx.x,
        d.payload["y"].get<double>() - ctx.y);
    }
  } else if (d.command_type == "mode.set") {
    const std::string mode = lower(trim(args.value("mode", "")));
    if (mode != "idle" && mode != "follow" && mode != "waypoint") {
      // estop / teleop 不允许由云端模型直接下发；语音本地快速路径另算。
      d.reject_reason = "云端不允许切到模式：" + mode;
      return d;
    }
    d.payload["mode"] = mode;
  } else if (d.command_type == "voice.say") {
    const std::string text = trim(args.value("text", ""));
    if (text.empty()) {
      d.reject_reason = "voice.say 缺少 text";
      return d;
    }
    if (text.size() > 200) {
      d.reject_reason = "voice.say 文本过长";
      return d;
    }
    d.payload["text"] = text;
  }

  if (confirm_required) {
    if (d.command_type == "nav.goto_poi" ||
      d.command_type == "nav.goto_indoor")
    {
      if (!ctx.have_pose || d.distance_m > confirm_distance_m) {
        d.need_confirm = true;
      }
    }
  }
  d.accepted = true;
  return d;
}

std::string build_local_command_envelope(
  const ActionDecision & d, const std::string & msg_id,
  const std::string & task_id, double ts)
{
  json env = {
    {"msg_id", msg_id},
    {"ts", ts},
    {"ttl_ms", 5000},
    {"priority", d.priority},
    {"command_type", d.command_type},
    {"task_id", task_id},
    {"payload", d.payload},
  };
  return env.dump();
}

bool is_confirm_text(const std::string & text)
{
  const std::string t = trim(text);
  if (t.empty()) {
    return false;
  }
  static const std::vector<std::string> kYes = {
    "确认", "确定", "可以", "好的", "好吧", "是的", "对", "执行", "继续", "没问题",
  };
  for (const auto & w : kYes) {
    if (t.find(w) != std::string::npos) {
      return true;
    }
  }
  return false;
}

bool is_cancel_text(const std::string & text)
{
  const std::string t = trim(text);
  if (t.empty()) {
    return false;
  }
  static const std::vector<std::string> kNo = {
    "取消", "算了", "不要", "不用", "不行", "别", "否", "不执行",
  };
  for (const auto & w : kNo) {
    if (t.find(w) != std::string::npos) {
      return true;
    }
  }
  return false;
}

}  // namespace cerberus_cloud_cpp
