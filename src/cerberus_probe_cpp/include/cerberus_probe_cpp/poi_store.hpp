// 地图命名点位（POI）的读写。
//
// 用途：网页在地图上点一个位置，起个名字（比如"柜台"），之后可以说
// 「小克，去柜台」直接导航过去。
//
// 存储：maps_dir/pois.json，按地图名分组：
//   { "room_1127_1827": [ {"name":"柜台","aliases":["前台"],"x":1.2,"y":-0.5,"yaw_deg":90}, ... ] }
// 跟随地图名分组，切地图不会串味。
//
// 安全：地图名和点位名都过白名单校验，杜绝路径穿越（点位名只用作 JSON
// 里的字符串，但地图名会参与文件名拼接，必须校验）。
#pragma once

#include <string>
#include <vector>

namespace cerberus_probe_cpp
{

struct Poi
{
  std::string name;                  // 显示名，也是语音匹配的主键
  std::vector<std::string> aliases;  // 语音别名（"前台" -> 同一个点位）
  double x{0.0};
  double y{0.0};
  double yaw_deg{0.0};
};

// 读某张地图的全部点位。文件不存在/损坏时返回空并填 error（不抛异常）。
bool load_pois(
  const std::string & maps_dir, const std::string & map_name,
  std::vector<Poi> & out, std::string & error);

// 整表覆盖写某张地图的点位。map_name 非法返回 false。
bool save_pois(
  const std::string & maps_dir, const std::string & map_name,
  const std::vector<Poi> & pois, std::string & error);

// 点位名/别名是否可用（非空、长度合理、不含会破坏 JSON 或语音匹配的字符）
bool valid_poi_name(const std::string & name);

// 在点位表里按名称或别名查找（完全相等，去空白）。
// 语音侧先做模糊匹配再调这里，避免"柜台东"误命中"柜台"。
const Poi * find_poi(const std::vector<Poi> & pois, const std::string & name);

}  // namespace cerberus_probe_cpp