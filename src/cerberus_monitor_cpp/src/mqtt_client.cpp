#include "cerberus_monitor_cpp/mqtt_client.hpp"

#include <cstdio>
#include <cstring>

namespace cerberus_monitor_cpp {

MqttClient::MqttClient(Options opts)
: opts_(std::move(opts))
{
  mosquitto_lib_init();
  mosq_ = mosquitto_new(opts_.client_id.c_str(), true, this);
  if (!mosq_) {
    log("mosquitto_new failed", true);
    return;
  }

  if (!opts_.username.empty()) {
    // 密码为空时传 nullptr：部分 broker 会把空串当"错误的凭据"拒绝
    const char * pw = opts_.password.empty() ? nullptr : opts_.password.c_str();
    mosquitto_username_pw_set(mosq_, opts_.username.c_str(), pw);
  }

  if (opts_.tls) {
    // ca_certs 留空 = 用系统 CA 库（Let's Encrypt 证书开箱即用）
    const char * ca = opts_.ca_certs.empty() ? nullptr : opts_.ca_certs.c_str();
    int rc = mosquitto_tls_set(mosq_, ca, nullptr, nullptr, nullptr, nullptr);
    if (rc != MOSQ_ERR_SUCCESS) {
      log(std::string("MQTT TLS setup failed: ") + mosquitto_strerror(rc), true);
    } else if (opts_.tls_insecure) {
      mosquitto_tls_insecure_set(mosq_, true);
    }
  }

  // 重连退避 1s 起、指数增长到 30s 封顶，broker 挂了不会疯狂重试
  mosquitto_reconnect_delay_set(mosq_, 1, 30, 1);

  mosquitto_connect_callback_set(mosq_, &MqttClient::on_connect_cb);
  mosquitto_disconnect_callback_set(mosq_, &MqttClient::on_disconnect_cb);
  mosquitto_message_callback_set(mosq_, &MqttClient::on_message_cb);
  mosquitto_log_callback_set(mosq_, &MqttClient::on_log_cb);
}

MqttClient::~MqttClient()
{
  stop();
  if (mosq_) {
    mosquitto_destroy(mosq_);
    mosq_ = nullptr;
  }
  mosquitto_lib_cleanup();
}

void MqttClient::connect()
{
  if (!mosq_) {
    return;
  }
  int rc = mosquitto_connect_async(
    mosq_, opts_.host.c_str(), opts_.port, opts_.keepalive);
  if (rc != MOSQ_ERR_SUCCESS) {
    // 端口非法、DNS 解析失败等：只记日志，不打断节点启动
    log(std::string("MQTT connect failed: ") + mosquitto_strerror(rc), true);
  }
  running_.store(true);
  net_thread_ = std::thread([this]() {
    while (running_.load()) {
      int r = mosquitto_loop(mosq_, 1000, 1);
      if (r != MOSQ_ERR_SUCCESS && r != MOSQ_ERR_NO_CONN) {
        if (!stopping_.load()) {
          log(std::string("MQTT loop error: ") + mosquitto_strerror(r), true);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
      }
      // loop 会自己处理重连；但连续失败时给一点退避，别空转烧 CPU
      if (!connected_.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
      }
    }
  });
}

void MqttClient::stop()
{
  stopping_.store(true);
  running_.store(false);
  if (net_thread_.joinable()) {
    net_thread_.join();
  }
  if (mosq_) {
    mosquitto_disconnect(mosq_);
  }
  connected_.store(false);
}

void MqttClient::publish(
  const std::string & topic, const std::string & json_payload)
{
  if (!mosq_) {
    return;
  }
  if (!connected_.load()) {
    int n = dropped_.fetch_add(1) + 1;
    if (n == 1 && !stopping_.load()) {
      log("MQTT not connected, dropping uplink to " + topic, true);
    }
  }
  int rc = mosquitto_publish(
    mosq_, nullptr, topic.c_str(),
    static_cast<int>(json_payload.size()), json_payload.data(),
    opts_.qos, false);
  if (rc != MOSQ_ERR_SUCCESS && rc != MOSQ_ERR_NO_CONN) {
    log(std::string("MQTT publish failed: ") + mosquitto_strerror(rc), true);
  }
}

void MqttClient::subscribe(const std::string & topic, MessageCallback cb)
{
  {
    std::lock_guard<std::mutex> lock(subs_mutex_);
    subs_[topic] = std::move(cb);
  }
  if (mosq_ && connected_.load()) {
    mosquitto_subscribe(mosq_, nullptr, topic.c_str(), opts_.qos);
  }
}

void MqttClient::handle_connect(int rc)
{
  connected_.store(rc == 0);
  if (rc == 0) {
    dropped_.store(0);
    {
      std::lock_guard<std::mutex> lock(subs_mutex_);
      for (const auto & kv : subs_) {
        // 重连后必须重新订阅：mosquitto 不保留上一次会话的订阅
        mosquitto_subscribe(mosq_, nullptr, kv.first.c_str(), opts_.qos);
      }
    }
    log("MQTT connected to " + opts_.host + ":" + std::to_string(opts_.port));
  } else {
    log("MQTT connect refused: " + std::string(mosquitto_strerror(rc)), true);
  }
  if (state_cb_) {
    state_cb_(connected_.load());
  }
}

void MqttClient::handle_message(
  const std::string & topic, const std::string & payload)
{
  MessageCallback cb;
  {
    std::lock_guard<std::mutex> lock(subs_mutex_);
    auto it = subs_.find(topic);
    if (it == subs_.end()) {
      return;
    }
    cb = it->second;
  }
  if (cb) {
    cb(payload);
  }
}

void MqttClient::log(const std::string & msg, bool error)
{
  // mosquitto 回调可能在网络线程里，printf 用锁串行化即可。
  // 节点侧日志走 ROS logger，这里只兜底（构造期 ROS logger 可能还没好）。
  std::lock_guard<std::mutex> lock(log_mutex_);
  std::fprintf(stderr, "[mqtt:%s] %s\n", error ? "ERR" : "INFO", msg.c_str());
}

void MqttClient::on_connect_cb(struct mosquitto * /*m*/, void * obj, int rc)
{
  static_cast<MqttClient *>(obj)->handle_connect(rc);
}

void MqttClient::on_disconnect_cb(struct mosquitto * /*m*/, void * obj, int rc)
{
  auto * self = static_cast<MqttClient *>(obj);
  self->connected_.store(false);
  if (!self->stopping_.load()) {
    self->log(
      "MQTT disconnected, rc=" + std::to_string(rc) + "; auto-reconnect enabled",
      true);
  }
  if (self->state_cb_) {
    self->state_cb_(false);
  }
}

void MqttClient::on_message_cb(
  struct mosquitto * /*m*/, void * obj, const struct mosquitto_message * msg)
{
  if (!msg || !msg->topic) {
    return;
  }
  std::string payload;
  if (msg->payload && msg->payloadlen > 0) {
    payload.assign(static_cast<const char *>(msg->payload),
      static_cast<size_t>(msg->payloadlen));
  }
  static_cast<MqttClient *>(obj)->handle_message(msg->topic, payload);
}

void MqttClient::on_log_cb(
  struct mosquitto * /*m*/, void * /*obj*/, int level, const char * str)
{
  if (level == MOSQ_LOG_ERR) {
    std::fprintf(stderr, "[mqtt] %s\n", str ? str : "");
  }
}

}  // namespace cerberus_monitor_cpp
