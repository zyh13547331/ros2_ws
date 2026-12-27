// 低延迟 MJPEG 中继（替代 web_video_server）。
//
// 为什么要自己写：web_video_server 忽略 fps 参数、且帧会排队。客户端带宽
// 一旦跟不上，队列越积越长，表现为「车都开过去了画面还没到」。这里每个
// 连接永远只取最新一帧：编码慢了、网络慢了就直接丢旧帧，延迟因此有上界。
//
// 另外只在有客户端连接时才编码（没有订阅者就不做 JPEG 编码），空转开销接近 0。
#include <httplib.h>
#include <signal.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace
{
using sensor_msgs::msg::Image;
using SteadyClock = std::chrono::steady_clock;

std::atomic<bool> g_running{true};

void on_signal(int) {g_running.store(false);}

// 只保存最新一帧。图像回调里绝不做拷贝/编码，只挂一个 shared_ptr（引用计数+1）。
struct FrameSlot
{
  std::mutex m;
  std::condition_variable cv;
  Image::ConstSharedPtr img;
  uint64_t seq = 0;      // 每来一帧 +1，用于判断「有没有新帧」
  uint64_t total = 0;    // 累计收到的帧数，/health 用
  double stamp = 0.0;    // 收到时刻（steady clock 秒）
};

double now_sec()
{
  return std::chrono::duration<double>(SteadyClock::now().time_since_epoch()).count();
}

int clamp_int(int v, int lo, int hi)
{
  return v < lo ? lo : (v > hi ? hi : v);
}

int param_int(const httplib::Request & req, const char * key, int def)
{
  if (!req.has_param(key)) {return def;}
  try {
    return std::stoi(req.get_param_value(key));
  } catch (const std::exception &) {
    return def;
  }
}

std::string param_str(
  const httplib::Request & req, const char * key, const std::string & def)
{
  return req.has_param(key) ? req.get_param_value(key) : def;
}

// ROS 图像 -> JPEG。
// 顺序是先缩放再转色：缩放后的像素少，cvtColor 的开销跟着降下来。
//
// 【2026-12-11】新增 encoding=="jpeg" 直通。
// 相机驱动的 publish_compressed 支路发的是【原始 JPEG 字节】，
// 此时当请求的宽高与帧一致（即不需要缩放）时，直接把字节发出去：
//   零解码、零色彩转换、零重编码。实测这块是本车最大的单点 CPU
//   （astra 70% 里有相当一部分是 uvc_mjpeg2rgb，relay 5.2% 是 imencode）。
// 需要缩放时（手机页 width=320 档）仍走解码+缩放+编码，功能不变。
bool encode_jpeg(
  const Image & msg, int want_w, int want_h, int quality,
  std::vector<uchar> & out)
{
  const int w = static_cast<int>(msg.width);
  const int h = static_cast<int>(msg.height);
  if (w <= 0 || h <= 0) {return false;}
  const auto & enc = msg.encoding;

  // ---- 直通分支：本来就是 JPEG，且不需要缩放 ----
  if (enc == "jpeg") {
    const bool no_scale =
      (want_w <= 0 || want_w >= w) && (want_h <= 0 || want_h >= h);
    if (no_scale) {
      out.assign(msg.data.begin(), msg.data.end());
      return !out.empty();
    }
    // 需要缩放：解码这一帧 JPEG（用 turbojpeg 路径，OpenCV 默认就是），
    // 再走下面的公共缩放/编码流程。
    const cv::Mat enc_mat(
      1, static_cast<int>(msg.data.size()), CV_8UC1,
      const_cast<uint8_t *>(msg.data.data()));
    cv::Mat decoded = cv::imdecode(enc_mat, cv::IMREAD_COLOR);
    if (decoded.empty()) {return false;}
    const int tw = std::min(want_w > 0 ? want_w : w, w);
    const int th = std::min(want_h > 0 ? want_h : h, h);
    cv::Mat scaled;
    const double sx = static_cast<double>(decoded.cols) / tw;
    const double sy = static_cast<double>(decoded.rows) / th;
    const bool integer_step =
      std::abs(sx - std::round(sx)) < 1e-6 && std::abs(sy - std::round(sy)) < 1e-6;
    cv::resize(
      decoded, scaled, cv::Size(tw, th), 0, 0,
      integer_step ? cv::INTER_AREA : cv::INTER_LINEAR);
    const std::vector<int> params2{
      cv::IMWRITE_JPEG_QUALITY, clamp_int(quality, 1, 100)};
    out.clear();
    return cv::imencode(".jpg", scaled, out, params2);
  }

  const size_t px = static_cast<size_t>(w) * static_cast<size_t>(h);
  auto * raw = const_cast<uint8_t *>(msg.data.data());
  // 【P3】必须按 msg.step 建 cv::Mat：行尾 padding 时按 width*ch 会错行/越界
  const size_t row = msg.step > 0 ? static_cast<size_t>(msg.step)
    : static_cast<size_t>(w) * 3;
  const int step = static_cast<int>(row);
  // 每行最少字节数按编码通道数算
  const size_t min_row_3 = static_cast<size_t>(w) * 3;
  const size_t min_row_1 = static_cast<size_t>(w);
  const size_t min_row_4 = static_cast<size_t>(w) * 4;
  const size_t need_3 = row * static_cast<size_t>(h);

  cv::Mat src;
  int code = -1;   // <0 表示已经是 BGR，不用转
  if (enc == "bgr8" && msg.data.size() >= need_3 && row >= min_row_3) {
    src = cv::Mat(h, w, CV_8UC3, raw, step);
  } else if (enc == "rgb8" && msg.data.size() >= need_3 && row >= min_row_3) {
    src = cv::Mat(h, w, CV_8UC3, raw, step);
    code = cv::COLOR_RGB2BGR;
  } else if (enc == "mono8" && msg.data.size() >= need_3 && row >= min_row_1) {
    src = cv::Mat(h, w, CV_8UC1, raw, step);
    code = cv::COLOR_GRAY2BGR;
  } else if (enc == "bgra8" && msg.data.size() >= need_3 && row >= min_row_4) {
    src = cv::Mat(h, w, CV_8UC4, raw, step);
    code = cv::COLOR_BGRA2BGR;
  } else if (enc == "rgba8" && msg.data.size() >= need_3 && row >= min_row_4) {
    src = cv::Mat(h, w, CV_8UC4, raw, step);
    code = cv::COLOR_RGBA2BGR;
  } else {
    return false;   // 不认识的编码直接跳过这一帧
  }
  (void)px;

  // 只缩不放：放大没有信息增益，纯浪费 CPU
  const int tw = std::min(want_w > 0 ? want_w : w, w);
  const int th = std::min(want_h > 0 ? want_h : h, h);
  const cv::Mat * use = &src;
  cv::Mat scaled;
  if (tw != w || th != h) {
    // 只有整数倍缩小时 INTER_AREA 才既快又好（它等于按块平均）。
    // 非整数倍（如 640x480 -> 480x360）时 INTER_AREA 会退化成很慢的实现，
    // 实测比全尺寸编码还贵一倍，所以那种情况用 INTER_LINEAR。
    const double sx = static_cast<double>(w) / tw;
    const double sy = static_cast<double>(h) / th;
    const bool integer_step =
      std::abs(sx - std::round(sx)) < 1e-6 && std::abs(sy - std::round(sy)) < 1e-6;
    const int interp = integer_step ? cv::INTER_AREA : cv::INTER_LINEAR;
    cv::resize(src, scaled, cv::Size(tw, th), 0, 0, interp);
    use = &scaled;
  }
  cv::Mat bgr;
  const cv::Mat * final_mat = use;
  if (code >= 0) {
    cv::cvtColor(*use, bgr, code);
    final_mat = &bgr;
  }

  const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, clamp_int(quality, 1, 100)};
  out.clear();
  return cv::imencode(".jpg", *final_mat, out, params);
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::signal(SIGINT, on_signal);
  ::signal(SIGTERM, on_signal);

  auto node = rclcpp::Node::make_shared("mjpeg_relay");
  const std::string host = node->declare_parameter<std::string>("host", "127.0.0.1");
  const int port = node->declare_parameter<int>("port", 8090);
  const std::string topic =
    node->declare_parameter<std::string>("topic", "/camera/color/image_raw");
  const int def_quality = node->declare_parameter<int>("quality", 60);
  const int def_fps = node->declare_parameter<int>("fps", 10);
  const int def_width = node->declare_parameter<int>("width", 0);
  const int def_height = node->declare_parameter<int>("height", 0);

  auto slot = std::make_shared<FrameSlot>();
  // keep_last(1)：队列深度 1。我们只关心最新帧，旧帧在 RMW 层就被覆盖掉。
  const auto qos = rclcpp::SensorDataQoS().keep_last(1);
  auto sub = node->create_subscription<Image>(
    topic, qos,
    [slot](Image::ConstSharedPtr msg) {
      {
        std::lock_guard<std::mutex> lk(slot->m);
        slot->img = msg;
        ++slot->seq;
        ++slot->total;
        slot->stamp = now_sec();
      }
      slot->cv.notify_all();
    });
  (void)sub;

  std::thread ros_thread([node]() {
      try {
        rclcpp::spin(node);
      } catch (const std::exception & e) {
        std::fprintf(stderr, "spin 异常: %s\n", e.what());
      }
    });

  httplib::Server svr;
  // MJPEG 是长连接：默认写超时会单方面把流掐断，这里放大到 10 分钟。
  svr.set_write_timeout(600, 0);
  svr.set_read_timeout(600, 0);

  svr.Get("/", [](const httplib::Request &, httplib::Response & res) {
      res.set_content(
        "<html><body style='font:14px monospace;background:#111;color:#ddd'>"
        "<h3>cerberus mjpeg relay</h3>"
        "<p><a style='color:#6cf' href='/stream'>/stream</a> | "
        "<a style='color:#6cf' href='/snapshot'>/snapshot</a> | "
        "<a style='color:#6cf' href='/health'>/health</a></p>"
        "<p>query: quality / width / height / fps</p></body></html>",
        "text/html; charset=utf-8");
    });

  svr.Get("/health", [slot, topic](const httplib::Request &, httplib::Response & res) {
      double age = -1.0;
      uint64_t total = 0;
      uint64_t seq = 0;
      int w = 0;
      int h = 0;
      {
        std::lock_guard<std::mutex> lk(slot->m);
        total = slot->total;
        seq = slot->seq;
        if (slot->img) {
          age = now_sec() - slot->stamp;
          w = static_cast<int>(slot->img->width);
          h = static_cast<int>(slot->img->height);
        }
      }
      char buf[512];
      std::snprintf(
        buf, sizeof(buf),
        "{\"ok\":%s,\"topic\":\"%s\",\"frames\":%llu,\"seq\":%llu,"
        "\"age_ms\":%.0f,\"width\":%d,\"height\":%d}",
        (age >= 0.0 && age < 3.0) ? "true" : "false",
        topic.c_str(),
        static_cast<unsigned long long>(total),
        static_cast<unsigned long long>(seq),
        age * 1000.0, w, h);
      res.set_content(buf, "application/json");
      res.set_header("Cache-Control", "no-store");
      res.set_header("Access-Control-Allow-Origin", "*");
    });

  svr.Get(
    "/snapshot",
    [slot, def_quality, def_width, def_height](
      const httplib::Request & req, httplib::Response & res) {
      Image::ConstSharedPtr frame;
      {
        std::lock_guard<std::mutex> lk(slot->m);
        frame = slot->img;
      }
      if (!frame) {
        res.status = 503;
        res.set_content("no frame yet", "text/plain");
        return;
      }
      std::vector<uchar> jpg;
      if (!encode_jpeg(
          *frame, param_int(req, "width", def_width),
          param_int(req, "height", def_height),
          param_int(req, "quality", def_quality), jpg))
      {
        res.status = 500;
        res.set_content("encode failed", "text/plain");
        return;
      }
      res.set_content(
        reinterpret_cast<const char *>(jpg.data()), jpg.size(), "image/jpeg");
      res.set_header("Cache-Control", "no-store");
      res.set_header("Access-Control-Allow-Origin", "*");
    });

  svr.Get(
    "/stream",
    [slot, def_quality, def_fps, def_width, def_height](
      const httplib::Request & req, httplib::Response & res) {
      const std::string type = param_str(req, "type", "mjpeg");
      if (type != "mjpeg") {
        res.status = 400;
        res.set_content("only type=mjpeg is supported", "text/plain");
        return;
      }
      const int quality = clamp_int(param_int(req, "quality", def_quality), 1, 100);
      const int want_w = param_int(req, "width", def_width);
      const int want_h = param_int(req, "height", def_height);
      const int fps = clamp_int(param_int(req, "fps", def_fps), 1, 60);
      const double min_dt = 1.0 / static_cast<double>(fps);

      res.set_header("Cache-Control", "no-store");
      res.set_header("Access-Control-Allow-Origin", "*");
      res.set_chunked_content_provider(
        "multipart/x-mixed-replace; boundary=frame",
        [slot, quality, want_w, want_h, min_dt,
         seen = uint64_t{0}, last = now_sec() - 1.0](
          size_t, httplib::DataSink & sink) mutable -> bool {
          if (!g_running.load()) {return false;}

          Image::ConstSharedPtr frame;
          {
            std::unique_lock<std::mutex> lk(slot->m);
            slot->cv.wait_for(
              lk, std::chrono::milliseconds(800), [&]() {
                return slot->seq != seen || !g_running.load();
              });
            if (!g_running.load()) {return false;}
            if (slot->seq == seen || !slot->img) {
              // 没有新帧。若连相机都断了（帧龄过大），主动断开让前端重连。
              return slot->img && (now_sec() - slot->stamp) < 3.0;
            }
            frame = slot->img;
            seen = slot->seq;
          }

          // 限帧：先睡到允许发送的时刻，睡醒后再取一次最新帧。
          // 睡眠期间堆积的帧在这里被直接丢掉 —— 这就是「永不排队」的关键。
          double t = now_sec();
          if (t - last < min_dt) {
            std::this_thread::sleep_for(
              std::chrono::duration<double>(last + min_dt - t));
            std::lock_guard<std::mutex> lk(slot->m);
            if (slot->img) {frame = slot->img;}
            seen = slot->seq;
            t = now_sec();
          }
          last = t;

          std::vector<uchar> jpg;
          if (!encode_jpeg(*frame, want_w, want_h, quality, jpg)) {
            return true;   // 这一帧编不出来就跳过，别断连接
          }

          char head[160];
          const int n = std::snprintf(
            head, sizeof(head),
            "\r\n--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %zu\r\n\r\n",
            jpg.size());
          if (n <= 0) {return false;}
          if (!sink.write(head, static_cast<size_t>(n))) {return false;}
          if (!sink.write(
              reinterpret_cast<const char *>(jpg.data()), jpg.size()))
          {
            return false;
          }
          return sink.is_writable();
        });
    });

  std::atomic<bool> listen_ok{true};
  std::thread http_thread([&]() {
      if (!svr.listen(host.c_str(), port)) {listen_ok.store(false);}
    });

  RCLCPP_INFO(
    node->get_logger(), "mjpeg relay 监听 %s:%d，话题 %s（fps=%d quality=%d）",
    host.c_str(), port, topic.c_str(), def_fps, def_quality);

  while (g_running.load() && listen_ok.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }
  if (!listen_ok.load()) {
    RCLCPP_ERROR(node->get_logger(), "端口 %d 绑定失败（是否被占用？）", port);
  }
  svr.stop();
  if (http_thread.joinable()) {http_thread.join();}
  rclcpp::shutdown();
  if (ros_thread.joinable()) {ros_thread.join();}
  return listen_ok.load() ? 0 : 1;
}
