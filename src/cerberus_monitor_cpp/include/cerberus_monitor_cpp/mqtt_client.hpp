// mosquitto C 客户端的 C++ 薄封装：只管连接/重连/收发，不掺业务逻辑。
// 对应 Python 版 mqtt_client.py，行为逐条对齐：
//   * connect_async + 后台网络线程：broker 不可达时不抛异常，自动重连；
//   * 订阅登记在 subscribe()，真正 SUBSCRIBE 在 on_connect 里重放，
//     这样每次重连都能自动恢复订阅（mosquitto 不会替我们记）；
//   * 断线期间发布只记一次告警，避免 2s 遥测把日志刷爆。
#pragma once

#include <mosquitto.h>

#include <atomic>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>

namespace cerberus_monitor_cpp {

// 订阅回调收到已解析好的 JSON 文本；解析交给调用方（节点里有 nlohmann）。
using MessageCallback = std::function<void(const std::string & payload)>;
// 连接状态变化回调，用于日志。
using StateCallback = std::function<void(bool connected)>;

class MqttClient
{
public:
  struct Options
  {
    std::string host = "127.0.0.1";
    int port = 1883;
    std::string client_id = "cerberus_cpp";
    int keepalive = 60;
    int qos = 1;
    std::string username;
    std::string password;
    bool tls = false;
    std::string ca_certs;
    bool tls_insecure = false;
  };

  explicit MqttClient(Options opts);
  ~MqttClient();

  MqttClient(const MqttClient &) = delete;
  MqttClient & operator=(const MqttClient &) = delete;

  // 非阻塞：起网络线程，连不上就按退避自动重试。
  void connect();
  void stop();

  bool is_connected() const {return connected_.load();}

  void publish(const std::string & topic, const std::string & json_payload);
  void subscribe(const std::string & topic, MessageCallback cb);

  void set_state_callback(StateCallback cb) {state_cb_ = std::move(cb);}

private:
  static void on_connect_cb(struct mosquitto * m, void * obj, int rc);
  static void on_disconnect_cb(struct mosquitto * m, void * obj, int rc);
  static void on_message_cb(struct mosquitto * m, void * obj,
    const struct mosquitto_message * msg);
  static void on_log_cb(struct mosquitto * m, void * obj, int level,
    const char * str);

  void handle_connect(int rc);
  void handle_message(const std::string & topic, const std::string & payload);
  void log(const std::string & msg, bool error = false);

  Options opts_;
  struct mosquitto * mosq_ = nullptr;
  std::thread net_thread_;
  std::atomic<bool> running_{false};
  std::atomic<bool> connected_{false};
  std::atomic<bool> stopping_{false};
  std::atomic<int> dropped_{0};

  std::mutex subs_mutex_;
  std::map<std::string, MessageCallback> subs_;

  StateCallback state_cb_;
  std::mutex log_mutex_;
};

}  // namespace cerberus_monitor_cpp
