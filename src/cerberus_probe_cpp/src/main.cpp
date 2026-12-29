// ros_probe 的 HTTP 层 + 入口。
// 1:1 移植自 ros_probe.py 的 Handler / do_GET / do_POST / main。
//
// 只监听 127.0.0.1；远程访问必须经 panel.py 反代（panel 自己控制暴露范围）。
// 单独拆出来是为了让 HTTP 路由与 ROS 逻辑解耦：改接口不用碰 ROS，反之亦然。
#include <httplib.h>
#include <signal.h>
#include <unistd.h>

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <set>
#include <string>
#include <thread>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>

#include "cerberus_probe_cpp/map_store.hpp"
#include "cerberus_probe_cpp/poi_store.hpp"
#include "cerberus_probe_cpp/probe_node.hpp"
#include "cerberus_probe_cpp/process_ctl.hpp"

using json = nlohmann::json;
using cerberus_probe_cpp::ProbeNode;

namespace
{
std::atomic<bool> g_allow_control{true};
std::atomic<bool> g_running{true};
// 【SV-4】控制路由鉴权：监听回环地址时沿用「panel 反代 + 本机信任」模型，
// 不要求 token（保持本机调试与网页面板兼容）；一旦 --host 绑定非回环地址，
// 所有 POST 控制路由必须携带共享 token（--token 或 CERBERUS_PROBE_TOKEN）。
std::string g_control_token;
std::atomic<bool> g_require_token{false};
// 仿真模式（--sim）：full.launch.py 直接起 slam + Nav2，没有 systemd 整机栈，
// /mapping/start|stop 改为控制当前栈上的 explore_node。只放开这两个路由，
// 其余写接口仍受 --read-only 限制（避免误改模块配置/写仓库 maps 目录）。
std::atomic<bool> g_sim_mode{false};

bool host_is_loopback(const std::string & h)
{
  return h == "127.0.0.1" || h == "localhost" || h == "::1" || h == "[::1]";
}

void on_sig(int) {g_running.store(false);}

// 统一的 JSON 响应
void reply_json(httplib::Response & res, const json & body, int code = 200)
{
  res.status = code;
  res.set_content(body.dump(), "application/json; charset=utf-8");
  res.set_header("Cache-Control", "no-store");
}

std::string query_value(const httplib::Request & req, const char * key,
  const std::string & def)
{
  return req.has_param(key) ? req.get_param_value(key) : def;
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string host = "127.0.0.1";
  int port = 8095;
  bool read_only = false;
  bool sim_mode = false;
  bool restore_stack = true;
  std::string stack_unit = "cerberus-stack.service";
  std::string modules_file = "/etc/default/cerberus-modules";
  std::string ws_dir_arg;

  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&](const char * def) -> std::string {
        return (i + 1 < argc) ? std::string(argv[++i]) : std::string(def);
      };
    if (a == "--host") {
      host = next("127.0.0.1");
    } else if (a == "--port") {
      port = std::atoi(next("8095").c_str());
    } else if (a == "--read-only") {
      read_only = true;
    } else if (a == "--sim") {
      sim_mode = true;
    } else if (a == "--ws-dir") {
      ws_dir_arg = next("");
    } else if (a == "--stack-unit") {
      stack_unit = next("cerberus-stack.service");
    } else if (a == "--modules-file") {
      modules_file = next("/etc/default/cerberus-modules");
    } else if (a == "--no-restore-stack") {
      restore_stack = false;
    } else if (a == "--token") {
      g_control_token = next("");
    }
  }
  if (g_control_token.empty()) {
    const char * tok = std::getenv("CERBERUS_PROBE_TOKEN");
    if (tok) {
      g_control_token = tok;
    }
  }
  g_require_token.store(!host_is_loopback(host));
  if (g_require_token.load() && g_control_token.empty()) {
    std::fprintf(stderr,
      "[SV-4] 警告：probe 绑定非回环地址 %s 但未配置 --token / "
      "CERBERUS_PROBE_TOKEN，所有控制路由将拒绝执行（返回 403）。\n",
      host.c_str());
  }
  g_allow_control.store(!read_only);
  g_sim_mode.store(sim_mode);

  // 路径都从 $HOME 派生，与 Python 版一致；仿真用 --ws-dir 指到仓库根
  const char * home = std::getenv("HOME");
  const std::string home_s = home ? home : "/root";
  const std::string ws_dir = ws_dir_arg.empty() ? (home_s + "/ros2_ws") : ws_dir_arg;
  const std::string maps_dir = ws_dir + "/src/cerberus_mapping/maps";
  const std::string save_script = ws_dir + "/save_map.py";

  rclcpp::init(argc, argv);
  auto node = std::make_shared<ProbeNode>(
    stack_unit, modules_file, restore_stack, ws_dir, maps_dir, save_script, sim_mode);

  // ROS 侧跑在独立线程：HTTP 服务是阻塞的，不能和 spin 抢同一个线程。
  // 必须用阻塞的 rclcpp::spin()：Python 版踩过 spin_once(timeout) 变忙等的坑，
  // C++ 里同理，阻塞 spin 才会真正睡在 rmw_wait 上。
  std::atomic<bool> ros_ok{true};
  std::thread ros_thread([&]() {
      try {
        rclcpp::spin(node);
      } catch (const std::exception & e) {
        std::fprintf(stderr, "spin 异常: %s\n", e.what());
        ros_ok.store(false);
      }
    });

  httplib::Server srv;

  // ---------------- GET ----------------
  srv.Get("/status", [&](const httplib::Request & req, httplib::Response & res) {
      try {
        res.status = 200;
        res.set_content(node->status_json(), "application/json; charset=utf-8");
        res.set_header("Cache-Control", "no-store");
      } catch (const std::exception & e) {
        reply_json(res, json{{"ok", false}, {"message", e.what()}}, 500);
      }
    });

  srv.Get("/pose", [&](const httplib::Request & req, httplib::Response & res) {
      try {
        res.status = 200;
        res.set_content(node->pose_json(), "application/json; charset=utf-8");
        res.set_header("Cache-Control", "no-store");
      } catch (const std::exception & e) {
        reply_json(res, json{{"ok", false}, {"message", e.what()}}, 500);
      }
    });

  // 遥控时网页要给"周围"一圈实时距离：激光按方向压成 N 条 + 三路超声波。
  srv.Get("/scan.json", [&](const httplib::Request & req, httplib::Response & res) {
      try {
        int sectors = 72;
        try {
          sectors = std::stoi(query_value(req, "sectors", "72"));
        } catch (const std::exception &) {
          sectors = 72;
        }
        res.status = 200;
        res.set_content(node->scan_json(sectors), "application/json; charset=utf-8");
        res.set_header("Cache-Control", "no-store");
      } catch (const std::exception & e) {
        reply_json(res, json{{"ok", false}, {"message", e.what()}}, 500);
      }
    });

  srv.Get("/system", [&](const httplib::Request & req, httplib::Response & res) {
      try {
        res.status = 200;
        res.set_content(node->system_json(), "application/json; charset=utf-8");
        res.set_header("Cache-Control", "no-store");
      } catch (const std::exception & e) {
        reply_json(res, json{{"ok", false}, {"message", e.what()}}, 500);
      }
    });

  srv.Get("/modules", [&](const httplib::Request & req, httplib::Response & res) {
      try {
        res.status = 200;
        res.set_content(node->modules_json(), "application/json; charset=utf-8");
        res.set_header("Cache-Control", "no-store");
      } catch (const std::exception & e) {
        reply_json(res, json{{"ok", false}, {"message", e.what()}}, 500);
      }
    });

  // 健康看板：每个功能模块是不是真的在出数据。
  // 与 /status 的区别：/status 只说「整机栈 / 建图」这种进程级状态，
  // 而这里会告诉你「语音节点根本没启动」「相机 3 秒没出图」这种
  // 以前只能翻日志才发现的事。
  srv.Get("/health", [&](const httplib::Request & req, httplib::Response & res) {
      try {
        res.status = 200;
        res.set_content(node->health_json(), "application/json; charset=utf-8");
        res.set_header("Cache-Control", "no-store");
      } catch (const std::exception & e) {
        reply_json(res, json{{"ok", false}, {"message", e.what()}}, 500);
      }
    });

  srv.Get("/map/meta", [&](const httplib::Request & req, httplib::Response & res) {
      try {
        res.status = 200;
        res.set_content(node->map_meta_json(), "application/json; charset=utf-8");
        res.set_header("Cache-Control", "no-store");
      } catch (const std::exception & e) {
        reply_json(res, json{{"ok", false}, {"message", e.what()}}, 500);
      }
    });

  // 命名点位（POI）：网页在地图上点一个位置起名，之后可语音导航过去。
  // ?map=xxx 指定地图（缺省取最近修改的那张，与网页默认选中一致）。
  srv.Get("/poi.json", [&](const httplib::Request & req, httplib::Response & res) {
      try {
        std::string map_name = query_value(req, "map", "");
        if (map_name.empty()) {
          const auto ms = cerberus_probe_cpp::list_maps(maps_dir);
          if (!ms.empty()) {
            map_name = ms.front().name;   // list_maps 已按 mtime 降序
          }
        }
        std::vector<cerberus_probe_cpp::Poi> pois;
        std::string err;
        if (!cerberus_probe_cpp::load_pois(maps_dir, map_name, pois, err) && !err.empty()) {
          // 文件损坏不该让整个页面挂掉，回报错误但给空数组
          reply_json(res, json{{"ok", false}, {"message", err},
              {"map", map_name}, {"points", json::array()}}, 200);
          return;
        }
        json arr = json::array();
        for (const auto & p : pois) {
          arr.push_back(json{
            {"name", p.name},
            {"aliases", p.aliases},
            {"x", p.x},
            {"y", p.y},
            {"yaw_deg", p.yaw_deg},
          });
        }
        reply_json(res, json{{"ok", true}, {"map", map_name}, {"points", arr}}, 200);
      } catch (const std::exception & e) {
        reply_json(res, json{{"ok", false}, {"message", e.what()}}, 500);
      }
    });

  srv.Get("/map.png", [&](const httplib::Request & req, httplib::Response & res) {
      try {
        int scale = 1;
        const std::string q = query_value(req, "scale", "1");
        try {
          scale = std::stoi(q);
        } catch (const std::exception &) {
          scale = 1;
        }
        scale = std::max(1, std::min(6, scale));
        // robot=0 不要车标：网页把车标当独立图层叠在图上，
        // 地图只在尺寸/内容变化时重下，车标按位姿高频跟随。
        const std::string rs = query_value(req, "robot", "1");
        const bool draw_robot = !(rs == "0" || rs == "false" || rs == "no");
        const std::string png = node->map_png(scale, draw_robot);
        res.status = 200;
        res.set_content(png, "image/png");
        res.set_header("Cache-Control", "no-store");
      } catch (const std::exception & e) {
        reply_json(res, json{{"ok", false}, {"message", std::string("渲染失败：") + e.what()}}, 500);
      }
    });

  // ---------------- POST ----------------
  auto guard = [](const httplib::Request & req, httplib::Response & res) -> bool {
      if (!g_allow_control.load()) {
        reply_json(res, json{{"ok", false}, {"message", "控制已禁用（只读模式）"}}, 403);
        return false;
      }
      if (g_require_token.load()) {
        // 支持 Authorization: Bearer <token> 或 X-Probe-Token: <token>
        std::string presented;
        if (req.has_header("X-Probe-Token")) {
          presented = req.get_header_value("X-Probe-Token");
        } else if (req.has_header("Authorization")) {
          const std::string auth = req.get_header_value("Authorization");
          const std::string prefix = "Bearer ";
          if (auth.rfind(prefix, 0) == 0) {
            presented = auth.substr(prefix.size());
          }
        }
        if (g_control_token.empty() || presented != g_control_token) {
          reply_json(res, json{{"ok", false},
              {"message", "probe 绑定非回环地址，控制接口需要有效 token"}}, 403);
          return false;
        }
      }
      return true;
    };
  // 仿真模式只放开建图/探索启停这两个路由（见 g_sim_mode 注释）
  auto guard_mapping = [&](const httplib::Request & req, httplib::Response & res) -> bool {
      if (g_sim_mode.load()) {
        return true;
      }
      return guard(req, res);
    };

  srv.Post("/mapping/start", [&](const httplib::Request & req, httplib::Response & res) {
      if (!guard_mapping(req, res)) {
        return;
      }
      json body;
      try {
        body = req.body.empty() ? json::object() : json::parse(req.body);
      } catch (const std::exception &) {
        body = json::object();
      }
      const std::string backend = body.value("backend", "slam_toolbox");
      if (backend != "slam_toolbox" && backend != "cartographer") {
        reply_json(res, json{{"ok", false}, {"message", "不支持的后端 " + backend}}, 400);
        return;
      }
      // 【P3】task_mode 白名单：原样透传到 launch 参数，非法值可能导致
      // mode_manager 起不来或落到意外模式。
      const std::string task_mode = body.value("task_mode", "idle");
      static const std::set<std::string> kTaskModes = {
        "idle", "teleop", "waypoint", "follow"};
      if (kTaskModes.count(task_mode) == 0) {
        reply_json(res, json{{"ok", false},
            {"message", "不支持的 task_mode: " + task_mode}}, 400);
        return;
      }
      std::string msg;
      const bool ok = node->processes().start_mapping(
        backend, body.value("use_task", false), task_mode,
        body.value("rviz", false), body.value("explore", false),
        body.value("restore_stack", true), msg);
      reply_json(res, json{{"ok", ok}, {"message", msg}}, ok ? 200 : 409);
    });

  srv.Post("/mapping/stop", [&](const httplib::Request & req, httplib::Response & res) {
      if (!guard_mapping(req, res)) {
        return;
      }
      json body;
      try {
        body = req.body.empty() ? json::object() : json::parse(req.body);
      } catch (const std::exception &) {
        body = json::object();
      }
      std::string msg;
      // restore_stack 缺省 false：不带这个字段就是"别拉起整机栈"。
      // 只有明确发 true 才恢复 —— 恢复整机栈等于让车重新上电运动，
      // 不能靠缺省值触发（2026-11-27 误启动事故的根因之一）。
      const bool ok = node->processes().stop_mapping(
        body.value("restore_stack", false) ? 1 : 0, msg);
      reply_json(res, json{{"ok", ok}, {"message", msg}}, ok ? 200 : 409);
    });

  srv.Post("/map/save", [&](const httplib::Request & req, httplib::Response & res) {
      if (!guard(req, res)) {
        return;
      }
      json body;
      try {
        body = req.body.empty() ? json::object() : json::parse(req.body);
      } catch (const std::exception &) {
        body = json::object();
      }
      const std::string name = body.value("name", "");
      if (!cerberus_probe_cpp::valid_map_name(name)) {
        reply_json(res, json{{"ok", false},
            {"message", "地图名不合法（只允许字母数字和 _.-，不能含路径）"}}, 409);
        return;
      }
      std::string msg;
      const bool ok = node->processes().save_map(name, msg);
      reply_json(res, json{{"ok", ok}, {"message", msg}}, ok ? 200 : 409);
    });

  srv.Post("/map/delete", [&](const httplib::Request & req, httplib::Response & res) {
      if (!guard(req, res)) {
        return;
      }
      json body;
      try {
        body = req.body.empty() ? json::object() : json::parse(req.body);
      } catch (const std::exception &) {
        body = json::object();
      }
      const std::string name = body.value("name", "");
      std::vector<std::string> removed;
      std::string err;
      // 与 /maps、/map/save 同源：用 --ws-dir 推导的 maps_dir，
      // 否则仿真（ws_dir=仓库根）下会去删 ~/ros2_ws 的旧目录。
      const bool ok = cerberus_probe_cpp::delete_map(maps_dir, name, removed, err);
      std::string msg;
      if (ok) {
        msg = "已删除：";
        for (size_t i = 0; i < removed.size(); ++i) {
          if (i) {
            msg += ", ";
          }
          msg += removed[i];
        }
      } else {
        msg = err;
      }
      reply_json(res, json{{"ok", ok}, {"message", msg}}, ok ? 200 : 409);
    });

  // 新增/修改一个点位。同名（含别名冲突）就覆盖，网页侧不用区分新增和编辑。
  srv.Post("/poi/save", [&](const httplib::Request & req, httplib::Response & res) {
      if (!guard(req, res)) {
        return;
      }
      json body;
      try {
        body = req.body.empty() ? json::object() : json::parse(req.body);
      } catch (const std::exception &) {
        reply_json(res, json{{"ok", false}, {"message", "请求体不是合法 JSON"}}, 400);
        return;
      }
      const std::string map_name = body.value("map", "");
      if (!cerberus_probe_cpp::valid_map_name(map_name)) {
        reply_json(res, json{{"ok", false}, {"message", "地图名不合法"}}, 409);
        return;
      }
      cerberus_probe_cpp::Poi poi;
      poi.name = body.value("name", "");
      if (!cerberus_probe_cpp::valid_poi_name(poi.name)) {
        reply_json(res, json{{"ok", false},
            {"message", "点位名不合法（1~32 字符，不能含引号/反斜杠/分号/竖线）"}}, 409);
        return;
      }
      if (!body.contains("x") || !body.contains("y") ||
        !body["x"].is_number() || !body["y"].is_number())
      {
        reply_json(res, json{{"ok", false}, {"message", "缺少数值型 x/y"}}, 400);
        return;
      }
      poi.x = body["x"].get<double>();
      poi.y = body["y"].get<double>();
      poi.yaw_deg = body.value("yaw_deg", 0.0);
      if (body.contains("aliases") && body["aliases"].is_array()) {
        for (const auto & a : body["aliases"]) {
          if (!a.is_string()) {
            continue;
          }
          const std::string s2 = a.get<std::string>();
          if (cerberus_probe_cpp::valid_poi_name(s2)) {
            poi.aliases.push_back(s2);
          }
        }
      }

      std::vector<cerberus_probe_cpp::Poi> pois;
      std::string err;
      if (!cerberus_probe_cpp::load_pois(maps_dir, map_name, pois, err)) {
        reply_json(res, json{{"ok", false}, {"message", err}}, 409);
        return;
      }
      // 删掉同名或别名冲突的旧记录，再追加（等价于"编辑"/"改名"）
      const std::string keep = poi.name;
      std::vector<std::string> keys = poi.aliases;
      keys.push_back(keep);
      auto conflicts = [&](const cerberus_probe_cpp::Poi & p) {
          for (const auto & k : keys) {
            if (p.name == k) {
              return true;
            }
            for (const auto & a : p.aliases) {
              if (a == k) {
                return true;
              }
            }
          }
          return false;
        };
      pois.erase(std::remove_if(pois.begin(), pois.end(), conflicts), pois.end());
      pois.push_back(poi);
      if (!cerberus_probe_cpp::save_pois(maps_dir, map_name, pois, err)) {
        reply_json(res, json{{"ok", false}, {"message", err}}, 500);
        return;
      }
      reply_json(res, json{{"ok", true}, {"message", "已保存：" + poi.name},
          {"count", static_cast<int>(pois.size())}}, 200);
    });

  srv.Post("/poi/delete", [&](const httplib::Request & req, httplib::Response & res) {
      if (!guard(req, res)) {
        return;
      }
      json body;
      try {
        body = req.body.empty() ? json::object() : json::parse(req.body);
      } catch (const std::exception &) {
        reply_json(res, json{{"ok", false}, {"message", "请求体不是合法 JSON"}}, 400);
        return;
      }
      const std::string map_name = body.value("map", "");
      const std::string name = body.value("name", "");
      if (!cerberus_probe_cpp::valid_map_name(map_name)) {
        reply_json(res, json{{"ok", false}, {"message", "地图名不合法"}}, 409);
        return;
      }
      std::vector<cerberus_probe_cpp::Poi> pois;
      std::string err;
      if (!cerberus_probe_cpp::load_pois(maps_dir, map_name, pois, err)) {
        reply_json(res, json{{"ok", false}, {"message", err}}, 409);
        return;
      }
      const size_t before = pois.size();
      pois.erase(std::remove_if(pois.begin(), pois.end(),
          [&](const cerberus_probe_cpp::Poi & p) {return p.name == name;}),
        pois.end());
      if (pois.size() == before) {
        reply_json(res, json{{"ok", false}, {"message", "没有这个点位：" + name}}, 404);
        return;
      }
      if (!cerberus_probe_cpp::save_pois(maps_dir, map_name, pois, err)) {
        reply_json(res, json{{"ok", false}, {"message", err}}, 500);
        return;
      }
      reply_json(res, json{{"ok", true}, {"message", "已删除：" + name},
          {"count", static_cast<int>(pois.size())}}, 200);
    });

  srv.Post("/modules", [&](const httplib::Request & req, httplib::Response & res) {
      if (!guard(req, res)) {
        return;
      }
      json body;
      try {
        body = req.body.empty() ? json::object() : json::parse(req.body);
      } catch (const std::exception &) {
        reply_json(res, json{{"ok", false}, {"message", "没有可应用的模块设置"}}, 409);
        return;
      }
      if (!body.contains("modules")) {
        reply_json(res, json{{"ok", false}, {"message", "没有可应用的模块设置"}}, 409);
        return;
      }
      std::string msg;
      const bool ok = node->set_modules_json(body["modules"].dump(), msg);
      reply_json(res, json{{"ok", ok}, {"message", msg}}, ok ? 200 : 409);
    });

  srv.Post("/stack/start", [&](const httplib::Request & req, httplib::Response & res) {
      if (!guard(req, res)) {
        return;
      }
      std::string msg;
      const bool ok = node->processes().control_stack("start", msg);
      reply_json(res, json{{"ok", ok}, {"message", msg}}, ok ? 200 : 409);
    });

  // ---- 语音独立启停 ----
  //
  // 为什么不复用 /modules（那个也会重启栈）：
  //   开关语音是「随时想用」的操作，不能每次都把车断连 40~60s。
  //   语音不碰任何传感器，只依赖 mode_manager 的服务，可单独拉起。
  //
  // 启动会阻塞约 4s（等它确认没秒退），因为「fork 成功」不等于
  // 「节点起来了」—— 麦克风被占用或模型缺失都会立刻退出，
  // 让用户在网页上直接看到原因，比让他们自己翻日志好。
  srv.Post("/voice/start", [&](const httplib::Request & req,
      httplib::Response & res) {
      if (!guard(req, res)) {
        return;
      }
      std::string msg;
      const bool ok = node->processes().start_voice(msg);
      reply_json(res, json{{"ok", ok}, {"message", msg}}, ok ? 200 : 409);
    });

  srv.Post("/voice/stop", [&](const httplib::Request & req, httplib::Response & res) {
      if (!guard(req, res)) {
        return;
      }
      std::string msg;
      const bool ok = node->processes().stop_voice(msg);
      reply_json(res, json{{"ok", ok}, {"message", msg}}, ok ? 200 : 409);
    });

  srv.Post("/stack/stop", [&](const httplib::Request & req, httplib::Response & res) {
      if (!guard(req, res)) {
        return;
      }
      std::string msg;
      const bool ok = node->processes().control_stack("stop", msg);
      reply_json(res, json{{"ok", ok}, {"message", msg}}, ok ? 200 : 409);
    });

  // cpp-httplib 0.10.3 会在「响应 status >= 400」时调用 error_handler，
  // 这会把业务层有意返回的 403/409 一并覆盖成 404。error_handler 只在
  // 真正没匹配到路由（body 仍为空）时才该接管，所以这里先看 body。
  srv.set_error_handler([](const httplib::Request & req, httplib::Response & res) {
      if (!res.body.empty()) {
        return;
      }
      reply_json(res, json{{"ok", false}, {"message", "not found"}}, 404);
    });

  std::signal(SIGINT, on_sig);
  std::signal(SIGTERM, on_sig);

  std::printf("ros_probe (C++) 已启动：http://%s:%d  (maps=%s, tf2=1)\n",
    host.c_str(), port, maps_dir.c_str());
  std::fflush(stdout);

  // listen 是阻塞的；用独立线程跑，主线程等信号后优雅退出。
  // 注意：绑定失败时 listen() 会立刻返回 false（端口被占等），
  // 若忽略就会留下一个「活着但不可访问」的进程，systemd 也看不出问题。
  std::atomic<bool> listen_ok{true};
  std::thread http_thread([&]() {
      if (!srv.listen(host.c_str(), port)) {
        std::fprintf(stderr, "ros_probe (C++) 无法监听 %s:%d（端口被占用？）\n",
          host.c_str(), port);
        listen_ok.store(false);
        g_running.store(false);
      }
    });

  while (g_running.load() && rclcpp::ok() && ros_ok.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

  srv.stop();
  if (http_thread.joinable()) {
    http_thread.join();
  }
  // 退出时顺手停掉自己拉起的建图，别留孤儿进程
  {
    std::string msg;
    node->processes().stop_mapping(0, msg);
  }
  rclcpp::shutdown();
  if (ros_thread.joinable()) {
    ros_thread.join();
  }
  return listen_ok.load() ? 0 : 1;
}
