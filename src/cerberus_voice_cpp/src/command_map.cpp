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

}  // namespace cerberus_voice_cpp
