#include <cstdio>
#include <fstream>
#include <string>

#include "cerberus_cloud_cpp/action_policy.hpp"

using namespace cerberus_cloud_cpp;

namespace
{
int g_fail = 0;
void check(const char * name, bool ok)
{
  std::printf("  %s  %s\n", ok ? "PASS" : "FAIL", name);
  if (!ok) {
    ++g_fail;
  }
}
}  // namespace

int main()
{
  MapInfo maps;
  PoiEntry poi;
  poi.map = "room";
  poi.name = "收银台";
  poi.aliases = {"前台"};
  poi.x = 1.2;
  poi.y = -0.5;
  maps.pois.push_back(poi);
  maps.default_map = "room";
  maps.have_bounds = true;
  maps.min_x = -10;
  maps.min_y = -10;
  maps.max_x = 10;
  maps.max_y = 10;

  PolicyContext ctx;
  ctx.mode = "idle";
  ctx.have_pose = true;
  ctx.x = 0.0;
  ctx.y = 0.0;

  {
    nlohmann::json a = {{"command_type", "nav.goto_poi"},
      {"args", {{"name", "前台"}}}};
    auto d = evaluate_action(a, ctx, maps, false, 3.0);
    check("POI 别名解析", d.accepted && d.poi_name == "收银台" &&
      d.payload.value("map", "") == "room");
  }
  {
    nlohmann::json a = {{"command_type", "nav.goto_poi"},
      {"args", {{"name", "不存在"}}}};
    auto d = evaluate_action(a, ctx, maps, false, 3.0);
    check("不存在 POI 被拒", !d.accepted);
  }
  {
    nlohmann::json a = {{"command_type", "nav.goto_indoor"},
      {"args", {{"x", 20.0}, {"y", 0.0}}}};
    auto d = evaluate_action(a, ctx, maps, false, 3.0);
    check("越界坐标被拒", !d.accepted);
  }
  {
    nlohmann::json a = {{"command_type", "mode.set"},
      {"args", {{"mode", "estop"}}}};
    auto d = evaluate_action(a, ctx, maps, false, 3.0);
    check("云端不能切 estop", !d.accepted);
  }
  {
    nlohmann::json a = {{"command_type", "teleop.cmd"},
      {"args", {{"vx", 0.2}}}};
    auto d = evaluate_action(a, ctx, maps, false, 3.0);
    check("速度命令不在白名单", !d.accepted);
  }
  {
    PolicyContext e = ctx;
    e.estop = true;
    nlohmann::json ok = {{"command_type", "nav.cancel"}, {"args", {}}};
    nlohmann::json bad = {{"command_type", "follow.start"}, {"args", {}}};
    check("急停放行 cancel",
      evaluate_action(ok, e, maps, false, 3.0).accepted);
    check("急停拒绝 follow", !evaluate_action(bad, e, maps, false, 3.0).accepted);
  }
  {
    nlohmann::json a = {{"command_type", "nav.goto_poi"},
      {"args", {{"name", "收银台"}}}};
    auto d = evaluate_action(a, ctx, maps, true, 1.0);
    check("长距离需要二次确认", d.accepted && d.need_confirm);
  }
  check("确认短语", is_confirm_text("好的，确认") && is_cancel_text("算了，取消"));

  std::printf("\n%s\n", g_fail == 0 ? "ALL PASS" : "FAILED");
  return g_fail == 0 ? 0 : 1;
}
