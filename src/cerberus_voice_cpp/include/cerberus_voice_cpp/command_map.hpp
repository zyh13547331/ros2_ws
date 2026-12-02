// 意图表：解析 + 匹配。纯逻辑，不依赖 ROS / sherpa，可单独做单测。
#ifndef CERBERUS_VOICE__COMMAND_MAP_HPP_
#define CERBERUS_VOICE__COMMAND_MAP_HPP_

#include <string>
#include <vector>

namespace cerberus_voice_cpp
{

// 单条规则：识别文本「包含」keyword 即切到 mode。
struct CommandRule
{
  std::string keyword;
  std::string mode;
};

// 解析 "跟随=follow;停止=idle" 形式的意图表。坏条目静默跳过（参数写错
// 不该让节点起不来，最差表现只是那条指令不生效）。
std::vector<CommandRule> parse_command_map(const std::string & spec);

// 返回第一条 keyword 命中的 mode；没命中返回空串。
// 「第一条命中即返回」是刻意的：一句话只执行一个动作，
// 避免「停止跟随」同时命中 停止 和 跟随 两条规则。
std::string match_intent(const std::vector<CommandRule> & rules, const std::string & text);

// 从「去柜台」「导航到前台」这类话里抽出点位名。
//
// 只在 text 里出现 nav_prefixes 中的某个前缀时才返回非空，取的是
// "前缀之后"的子串（去掉尾部标点）。这样「去柜台」->"柜台"，
// 「去柜台拿东西」->"柜台拿东西"（由调用方再查表，查不到就不导航），
// 不会把「今天不去」误判成导航。
std::string match_poi_target(
  const std::string & text, const std::vector<std::string> & nav_prefixes);

// 去首尾空白（多个 .cpp 都要用，放这里统一一份）。
std::string strip(const std::string & s);

}  // namespace cerberus_voice_cpp

#endif  // CERBERUS_VOICE__COMMAND_MAP_HPP_
