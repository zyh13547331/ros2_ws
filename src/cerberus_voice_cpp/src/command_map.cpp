#include "cerberus_voice_cpp/command_map.hpp"

#include <algorithm>
#include <cctype>

namespace cerberus_voice_cpp
{

std::string strip(const std::string & s)
{
  const auto not_space = [](unsigned char ch) {return !std::isspace(ch); };
  auto begin = std::find_if(s.begin(), s.end(), not_space);
  auto end = std::find_if(s.rbegin(), s.rend(), not_space).base();
  return begin < end ? std::string(begin, end) : std::string();
}

std::vector<CommandRule> parse_command_map(const std::string & spec)
{
  std::vector<CommandRule> rules;
  std::string item;
  auto consume = [&rules, &item]() {
      const auto eq = item.find('=');
      if (eq != std::string::npos) {
        auto keyword = strip(item.substr(0, eq));
        auto mode = strip(item.substr(eq + 1));
        if (!keyword.empty() && !mode.empty()) {
          rules.push_back(CommandRule{keyword, mode});
        }
      }
      item.clear();
    };
  for (const char c : spec) {
    if (c == ';') {
      consume();
    } else {
      item.push_back(c);
    }
  }
  consume();  // 最后一条可能没有分号结尾
  return rules;
}

std::string match_intent(const std::vector<CommandRule> & rules, const std::string & text)
{
  for (const auto & rule : rules) {
    if (text.find(rule.keyword) != std::string::npos) {
      return rule.mode;
    }
  }
  return {};
}

std::string match_poi_target(
  const std::string & text, const std::vector<std::string> & nav_prefixes)
{
  // 前缀越长越具体，先试长的（"导航到"优先于"到"），否则「导航到柜台」
  // 会被"到"先命中、剩下"柜台"倒也对，但「去」出现在句中时更易误判。
  std::vector<std::string> sorted = nav_prefixes;
  std::sort(sorted.begin(), sorted.end(),
    [](const std::string & a, const std::string & b) {return a.size() > b.size();});

  for (const auto & pre : sorted) {
    if (pre.empty()) {
      continue;
    }
    const auto pos = text.find(pre);
    if (pos == std::string::npos) {
      continue;
    }
    std::string rest = text.substr(pos + pre.size());
    // 去掉尾部标点/空白（ASR 会补句号）
    while (!rest.empty()) {
      const unsigned char c = static_cast<unsigned char>(rest.back());
      if (c == ' ' || c == '\t' || c == '.' || c == ',' || c == '!' || c == '?' ||
        c == 0xE3 || c == 0x82 || c == 0x80)   // UTF-8 全角标点的残余字节
      {
        rest.pop_back();
      } else {
        break;
      }
    }
    // 再去掉开头的空白
    rest = strip(rest);
    // 去掉完整的全角标点（"。"=E3 80 82 已被上面拆散，这里兜底）
    const std::string puncts[] = {u8"。", u8"，", u8"！", u8"？", u8"、", u8" "};
    for (const auto & pc : puncts) {
      while (rest.size() >= pc.size() && rest.compare(rest.size() - pc.size(), pc.size(), pc) == 0) {
        rest.erase(rest.size() - pc.size());
      }
    }
    rest = strip(rest);
    if (!rest.empty()) {
      return rest;
    }
  }
  return {};
}

}  // namespace cerberus_voice_cpp
