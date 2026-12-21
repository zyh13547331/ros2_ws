// 语音工具调用动作的本地安全策略层。
//
// 云端/LLM 只输出结构化 actions；本模块负责：
//   * command_type 白名单
//   * 参数校验（POI 必须存在、坐标必须在图内等）
//   * 急停锁存时只放行安全动作
//   * 危险动作标记 need_confirm（交给上层做二次确认）
//
// 这里不依赖 ROS / 音频，方便单独做单元测试。
#pragma once

#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace cerberus_cloud_cpp
{
struct PoiEntry
{
  std::string map;
  std::string name;
  std::vector<std::string> aliases;
  double x = 0.0;
  double y = 0.0;
};

struct MapInfo
{
  std::string maps_dir;
  std::string default_map;
  std::vector<PoiEntry> pois;
  bool have_bounds = false;
  double min_x = 0.0;
  double min_y = 0.0;
  double max_x = 0.0;
  double max_y = 0.0;
};

struct PolicyContext
{
  std::string mode;
  bool estop = false;
  bool have_pose = false;
  double x = 0.0;
  double y = 0.0;
  std::string last_poi;
};

struct ActionDecision
{
  bool accepted = false;
  bool need_confirm = false;
  bool silent = false;
  std::string command_type;
  nlohmann::json payload = nlohmann::json::object();
  int priority = 2;
  double distance_m = 0.0;
  std::string poi_name;
  std::string reject_reason;
};

// 读取 maps_dir/pois.json，并尝试从对应地图 yaml + pgm 解析图幅边界。
MapInfo load_map_info(const std::string & maps_dir);

// 校验单条 action，返回可直接转成 /cerberus/local_command 信封的结果。
ActionDecision evaluate_action(
  const nlohmann::json & action,
  const PolicyContext & ctx,
  const MapInfo & maps,
  bool confirm_required,
  double confirm_distance_m);

// 把策略通过的 action 转成 remote_bridge 认的本地命令信封。
std::string build_local_command_envelope(
  const ActionDecision & decision, const std::string & msg_id,
  const std::string & task_id, double ts);

// 常见的确认/取消短语识别（本地处理，不再发给云端）。
bool is_confirm_text(const std::string & text);
bool is_cancel_text(const std::string & text);

}  // namespace cerberus_cloud_cpp
