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
#include <string>
#include <thread>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>

#include "cerberus_probe_cpp/map_store.hpp"
#include "cerberus_probe_cpp/probe_node.hpp"
#include "cerberus_probe_cpp/process_ctl.hpp"

using json = nlohmann::json;
using cerberus_probe_cpp::ProbeNode;

namespace
{
std::atomic<bool> g_allow_control{true};
std::atomic<bool> g_running{true};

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
  bool restore_stack = true;
  std::string stack_unit = "cerberus-stack.service";
  std::string modules_file = "/etc/default/cerberus-modules";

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
    } else if (a == "--stack-unit") {
      stack_unit = next("cerberus-stack.service");
    } else if (a == "--modules-file") {
      modules_file = next("/etc/default/cerberus-modules");
    } else if (a == "--no-restore-stack") {
      restore_stack = false;
    }
  }
  g_allow_control.store(!read_only);

  // 路径都从 $HOME 派生，与 Python 版一致
  const char * home = std::getenv("HOME");
  const std::string home_s = home ? home : "/root";
  const std::string ws_dir = home_s + "/ros2_ws";
  const std::string maps_dir = ws_dir + "/src/cerberus_mapping/maps";
  const std::string save_script = ws_dir + "/save_map.py";

  rclcpp::init(argc, argv);
  auto node = std::make_shared<ProbeNode>(
    stack_unit, modules_file, restore_stack, ws_dir, maps_dir, save_script);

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
  srv.Get("/status", [&](const httplib::Request &, httplib::Response & res) {
      try {
        res.status = 200;
        res.set_content(node->status_json(), "application/json; charset=utf-8");
        res.set_header("Cache-Control", "no-store");
      } catch (const std::exception & e) {
        reply_json(res, json{{"ok", false}, {"message", e.what()}}, 500);
      }
    });

  srv.Get("/pose", [&](const httplib::Request &, httplib::Response & res) {
      try {
        res.status = 200;
        res.set_content(node->pose_json(), "application/json; charset=utf-8");
        res.set_header("Cache-Control", "no-store");
      } catch (const std::exception & e) {
        reply_json(res, json{{"ok", false}, {"message", e.what()}}, 500);
      }
    });

  srv.Get("/system", [&](const httplib::Request &, httplib::Response & res) {
      try {
        res.status = 200;
        res.set_content(node->system_json(), "application/json; charset=utf-8");
        res.set_header("Cache-Control", "no-store");
      } catch (const std::exception & e) {
        reply_json(res, json{{"ok", false}, {"message", e.what()}}, 500);
      }
    });

  srv.Get("/modules", [&](const httplib::Request &, httplib::Response & res) {
      try {
        res.status = 200;
        res.set_content(node->modules_json(), "application/json; charset=utf-8");
        res.set_header("Cache-Control", "no-store");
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
        const std::string png = node->map_png(scale);
        res.status = 200;
        res.set_content(png, "image/png");
        res.set_header("Cache-Control", "no-store");
      } catch (const std::exception & e) {
        reply_json(res, json{{"ok", false}, {"message", std::string("渲染失败：") + e.what()}}, 500);
      }
    });

  // ---------------- POST ----------------
  auto guard = [](httplib::Response & res) -> bool {
      if (!g_allow_control.load()) {
        reply_json(res, json{{"ok", false}, {"message", "控制已禁用（只读模式）"}}, 403);
        return false;
      }
      return true;
    };

  srv.Post("/mapping/start", [&](const httplib::Request & req, httplib::Response & res) {
      if (!guard(res)) {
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
      std::string msg;
      const bool ok = node->processes().start_mapping(
        backend, body.value("use_task", false), body.value("task_mode", "idle"),
        body.value("rviz", false), body.value("explore", false),
        body.value("restore_stack", true), msg);
      reply_json(res, json{{"ok", ok}, {"message", msg}}, ok ? 200 : 409);
    });

  srv.Post("/mapping/stop", [&](const httplib::Request & req, httplib::Response & res) {
      if (!guard(res)) {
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
      if (!guard(res)) {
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
      if (!guard(res)) {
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
      const char * home2 = std::getenv("HOME");
      const std::string maps = std::string(home2 ? home2 : "/root") +
        "/ros2_ws/src/cerberus_mapping/maps";
      const bool ok = cerberus_probe_cpp::delete_map(maps, name, removed, err);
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

  srv.Post("/modules", [&](const httplib::Request & req, httplib::Response & res) {
      if (!guard(res)) {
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

  srv.Post("/stack/start", [&](const httplib::Request &, httplib::Response & res) {
      if (!guard(res)) {
        return;
      }
      std::string msg;
      const bool ok = node->processes().control_stack("start", msg);
      reply_json(res, json{{"ok", ok}, {"message", msg}}, ok ? 200 : 409);
    });

  srv.Post("/stack/stop", [&](const httplib::Request &, httplib::Response & res) {
      if (!guard(res)) {
        return;
      }
      std::string msg;
      const bool ok = node->processes().control_stack("stop", msg);
      reply_json(res, json{{"ok", ok}, {"message", msg}}, ok ? 200 : 409);
    });

  // cpp-httplib 0.10.3 会在「响应 status >= 400」时调用 error_handler，
  // 这会把业务层有意返回的 403/409 一并覆盖成 404。error_handler 只在
  // 真正没匹配到路由（body 仍为空）时才该接管，所以这里先看 body。
  srv.set_error_handler([](const httplib::Request &, httplib::Response & res) {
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
