// 语音控制节点（编排层）。
//
//   麦克风 -> VAD 切句 -> SenseVoice 识别 -> 唤醒窗口/意图匹配 -> 切模式
//
// 交互协议（防常开误触发）：
//   1. 说出唤醒词（默认「乐乐」，支持分号分隔的听写别名了了/勒勒…）
//      -> 喇叭播「在的」，开 wake_window 秒命令窗口，发 status=awake
//   2. 窗口内下一句命中 command_map -> 执行切模式，发 status=cmd，关窗
//      窗口内说错 -> 保持开窗到超时（可重试）
//   3. 窗口超时 -> 发 status=idle；窗口外的话只转写不动作
//   每条原始转写都发 text_topic（云端商品推荐 API 挂这个），
//   状态变化发 status_topic（网页语音卡片显状态灯/倒计时/记录）。
//
// 本文件只做三件事：声明参数、起线程、把文本变成动作。
// 具体能力都在独立模块里，各管一段、互不认识：
//   audio_capture.hpp  AlsaCapture/AlsaPlayback —— ALSA 录音/放音设备
//   asr_engine.hpp     AsrEngine   —— sherpa C API（VAD 切句 + 识别），RAII
//   command_map.hpp    parse/match —— 意图表解析与匹配（纯逻辑）
//   wav_reader.hpp     read_wav_pcm —— WAV 解析（自检 + 提示音加载）
//
// 线程布局（rclcpp 默认单线程 executor，重活都不能放回调里）：
//   采集线程   AlsaCapture.read -> AsrEngine.feed（实时路径）
//   自检线程   wav -> AsrEngine.feed（test_wav 非空时替代采集线程）
//   识别线程   AsrEngine.wait_segment/decode -> results_ 队列
//   放音线程   应答队列 -> AlsaPlayback.play（播「在的」不卡采集/executor）
//   主线程     50ms timer：results_ -> 唤醒窗口判定 + 发布 + SetMode 请求
//
// 安全边界（刻意的）：
//   * 语音只允许切模式（含软急停），不碰 teleop 速度、不解除急停。
//   * 意图匹配不到就只发文本不动作，环境音/闲聊不会让车乱动。
//   * 唤醒窗口一次只认一条指令，执行完即关窗。

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "cerberus_msgs/srv/set_mode.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "cerberus_voice_cpp/asr_engine.hpp"
#include "cerberus_voice_cpp/audio_capture.hpp"
#include "cerberus_voice_cpp/command_map.hpp"
#include "cerberus_voice_cpp/wav_reader.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace
{

using cerberus_voice_cpp::AsrEngine;
using cerberus_voice_cpp::AsrOptions;
using cerberus_voice_cpp::AlsaCapture;

namespace
{
// 分号/逗号/空格分隔的简单列表（配置里用）
std::vector<std::string> split_list(const std::string & spec)
{
  std::vector<std::string> out;
  std::string cur;
  for (size_t i = 0; i < spec.size(); ++i) {
    const unsigned char c = static_cast<unsigned char>(spec[i]);
    // 分号、逗号、空格都当分隔符；全角分号/逗号（E3 80 81 / EF BC 8C）单独判
    const bool is_fullsep =
      (i + 2 < spec.size() && c == 0xEF && static_cast<unsigned char>(spec[i + 1]) == 0xBC &&
      (static_cast<unsigned char>(spec[i + 2]) == 0x8C || static_cast<unsigned char>(spec[i + 2]) == 0x9B));
    if (c == ';' || c == ',' || c == ' ' || is_fullsep) {
      if (!cur.empty()) {
        out.push_back(cur);
        cur.clear();
      }
      if (is_fullsep) {
        i += 2;
      }
    } else {
      cur.push_back(spec[i]);
    }
  }
  if (!cur.empty()) {
    out.push_back(cur);
  }
  return out;
}
}  // namespace
using cerberus_voice_cpp::AlsaPlayback;
using cerberus_voice_cpp::CommandRule;

constexpr int kSampleRate = 16000;

// 把字符串按分号拆成去空白的非空片段（唤醒词别名表用）。
// SenseVoice 对叠词/儿化常听成「小可/小哥/晓克」，只配一个词唤醒率会低。
std::vector<std::string> split_semi(const std::string & s)
{
  std::vector<std::string> out;
  std::string item;
  for (const char c : s) {
    if (c == ';') {
      auto t = cerberus_voice_cpp::strip(item);
      if (!t.empty()) {
        out.push_back(t);
      }
      item.clear();
    } else {
      item.push_back(c);
    }
  }
  auto t = cerberus_voice_cpp::strip(item);
  if (!t.empty()) {
    out.push_back(t);
  }
  return out;
}

// 把任意文本包成 JSON 字符串字段值（只转义 \ 和 "，UTF-8 中文原样透传）。
std::string json_escape(const std::string & s)
{
  std::string o;
  o.reserve(s.size() + 8);
  for (const char c : s) {
    if (c == '"' || c == '\\') {
      o.push_back('\\');
      o.push_back(c);
    } else if (c == '\n') {
      o += "\\n";
    } else {
      o.push_back(c);
    }
  }
  return o;
}

class VoiceControlNode final : public rclcpp::Node
{
public:
  VoiceControlNode()
  : Node("voice_control_node")
  {
    declare_params();

    // 模型加载放构造里：失败 = 节点起不来，比运行中报错干净
    AsrOptions asr;
    asr.model_path = model_path_;
    asr.tokens_path = tokens_path_;
    asr.num_threads = num_threads_;
    asr.vad_model = vad_path_;
    asr.vad_threshold = vad_threshold_;
    asr.min_silence_duration = min_silence_;
    asr.max_speech_duration = max_speech_;
    asr.sample_rate = kSampleRate;
    engine_ = std::make_unique<AsrEngine>(asr);

    text_pub_ = create_publisher<std_msgs::msg::String>(text_topic_, 10);
    intent_pub_ = create_publisher<std_msgs::msg::String>(intent_topic_, 10);
    // 语音导航命令走桥的本地入口，不直接连 MQTT（免得语音节点也要 broker 凭据）
    cmd_pub_ = create_publisher<std_msgs::msg::String>(
      declare_parameter<std::string>("local_cmd_topic", "/cerberus/local_command"), 10);
    if (!status_topic_.empty()) {
      status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, 10);
      level_pub_ = create_publisher<std_msgs::msg::String>(
        declare_parameter<std::string>(
          "level_topic", "/cerberus/voice/level"), 10);
    }
    mode_client_ = create_client<cerberus_msgs::srv::SetMode>(mode_service_);
    if (!gateway_state_topic_.empty()) {
      gateway_state_sub_ = create_subscription<std_msgs::msg::String>(
        gateway_state_topic_, 10,
        [this](std_msgs::msg::String::ConstSharedPtr msg) {on_gateway_state(*msg);});
    }
    if (!reply_topic_.empty()) {
      reply_sub_ = create_subscription<std_msgs::msg::String>(
        reply_topic_, 10,
        [this](std_msgs::msg::String::ConstSharedPtr msg) {on_voice_reply(*msg);});
    }
    drain_timer_ = create_wall_timer(
      std::chrono::milliseconds(50), std::bind(&VoiceControlNode::drain_results, this));

    // 半双工跨进程协调：云端 TTS 想用喇叭时，先调这个服务让本节点把麦克风
    // 让出来，播完再调一次释放。服务是「阻塞到设备真的释放」才返回，所以
    // 云端拿到响应就能安全 aplay。
    // 全双工模式下服务照样存在，但直接秒回（设备不冲突）。
    if (half_duplex_ && !release_service_.empty()) {
      release_srv_ = create_service<std_srvs::srv::SetBool>(
        release_service_,
        [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
        std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
          const bool want_hold = req->data;
          {
            std::lock_guard<std::mutex> lock(capture_mutex_);
            external_hold_ = want_hold;
            // 兜底：调用方崩了就没人来释放，30s 后自动收回麦克风
            external_hold_until_ = std::chrono::steady_clock::now() +
            std::chrono::seconds(30);
          }
          capture_cv_.notify_all();
          if (want_hold) {
            std::unique_lock<std::mutex> lock(capture_mutex_);
            const bool ok = capture_cv_.wait_for(lock, std::chrono::seconds(5), [this] {
              return !running_ || capture_paused_;
            });
            res->success = ok;
            res->message = ok ? "麦克风已释放" : "等待录音释放超时（5s）";
          } else {
            res->success = true;
            res->message = "麦克风已交还";
          }
        });
      RCLCPP_INFO(get_logger(), "麦克风借用服务：%s（半双工）", release_service_.c_str());
    }

    load_reply_sound();  // 提示音读进内存；读不到只是不出声，不影响启动

    running_ = true;
    recognize_thread_ = std::thread([this] {recognize_loop(); });
    reply_thread_ = std::thread([this] {reply_loop(); });
    // test_wav 非空：离线自检（喂 wav 后自动退出）；否则实时麦克风
    feeder_thread_ = std::thread(
      [this] {test_wav_.empty() ? capture_loop() : wav_test_loop(); });

    RCLCPP_INFO(
      get_logger(),
      "voice control started: model=%s vad=%s alsa=%s wake=%s(+%zu别名) session=%.1fs service=%s",
      model_path_.c_str(), vad_path_.c_str(), alsa_device_.c_str(),
      wake_word_.empty() ? "(无，听到指令即执行)" : wake_word_.c_str(),
      wake_aliases_.size(), effective_window_s(), mode_service_.c_str());
    RCLCPP_INFO(
      get_logger(),
      "audio: capture_agc=%s target_rms=%.3f max_gain=%.2f reply_gain=%.1fdB",
      capture_agc_enabled_ ? "on" : "off", agc_target_rms_,
      agc_max_gain_, reply_gain_db_);
    for (const auto & rule : rules_) {
      RCLCPP_INFO(
        get_logger(), "  语音指令: \"%s\" -> %s", rule.keyword.c_str(), rule.mode.c_str());
    }
  }

  ~VoiceControlNode() override
  {
    running_ = false;
    reply_cv_.notify_all();
    if (engine_) {
      // 【PV-2】唤醒可能阻塞在 wait_segment() 的识别线程，否则 join 会挂死
      engine_->stop();
    }
    if (feeder_thread_.joinable()) {
      feeder_thread_.join();
    }
    if (recognize_thread_.joinable()) {
      recognize_thread_.join();
    }
    if (reply_thread_.joinable()) {
      reply_thread_.join();
    }
    // 线程全停了再析构 engine_（它们还持有 VAD/recognizer 的调用）
    engine_.reset();
  }

private:
  // ------------------------------------------------------------------ 参数

  void declare_params()
  {
    const std::string model_dir = declare_parameter<std::string>(
      "model_dir",
      "/root/models/models/xiaowangge--sherpa-onnx-sense-voice-small/snapshots/master");
    model_path_ = declare_parameter<std::string>("model_path", model_dir + "/model_q8.onnx");
    tokens_path_ = declare_parameter<std::string>("tokens_path", model_dir + "/tokens.txt");
    vad_path_ = declare_parameter<std::string>("vad_model", model_dir + "/silero-vad/model.onnx");
    // 设备用 plughw 直连 voicehat（卡0）：default 走 pulseaudio 插件，
    // 同进程再开一条放音流时录音 hw_params 会被判 Invalid argument；
    // plughw:0,0 实测同卡录+放双工正常。
    alsa_device_ = declare_parameter<std::string>("alsa_device", "plughw:0,0");
    mic_channel_ = static_cast<int>(declare_parameter<int>("mic_channel", -1));
    num_threads_ = static_cast<int>(declare_parameter<int64_t>("num_threads", 1));
    vad_threshold_ = static_cast<float>(declare_parameter<double>("vad_threshold", 0.5));
    min_silence_ = static_cast<float>(declare_parameter<double>("min_silence_duration", 0.5));
    max_speech_ = static_cast<float>(declare_parameter<double>("max_speech_duration", 8.0));
    gain_ = static_cast<float>(declare_parameter<double>("gain", 1.0));
    capture_agc_enabled_ = declare_parameter<bool>("capture_agc_enabled", true);
    agc_target_rms_ = static_cast<float>(
      declare_parameter<double>("capture_agc_target_rms", 0.06));
    agc_max_gain_ = static_cast<float>(
      declare_parameter<double>("capture_agc_max_gain", 2.2));
    agc_min_gain_ = static_cast<float>(
      declare_parameter<double>("capture_agc_min_gain", 0.7));
    agc_noise_floor_ = static_cast<float>(
      declare_parameter<double>("capture_agc_noise_floor", 0.006));
    reply_gain_db_ = static_cast<float>(
      declare_parameter<double>("reply_gain_db", 3.0));
    wake_word_ = cerberus_voice_cpp::strip(declare_parameter<std::string>("wake_word", "乐乐"));
    // 听写别名（分号分隔）：SenseVoice 对叠词常听成「了了/勒勒/乐乐乐」，
    // 只配一个词唤醒率会低。命中任意一个都算唤醒。
    wake_aliases_ = split_semi(declare_parameter<std::string>(
          "wake_aliases", "了了;勒勒;乐乐乐;落落;洛洛"));
    // 唤醒后听指令的窗口。保留 wake_window 兼容旧配置；
    // session_window 是“一次唤醒聊一会儿”的会话窗口，唤醒后默认聊 30s。
    wake_window_ = static_cast<float>(declare_parameter<double>("wake_window", 6.0));
    session_window_ = static_cast<float>(declare_parameter<double>("session_window", 30.0));
    session_max_misses_ = static_cast<int>(
      declare_parameter<int64_t>("session_max_misses", 2));
    // 应答提示音（唤醒后播「在的」）。置空=不出声；相对路径按包 share 目录解析。
    reply_wav_ = declare_parameter<std::string>("reply_wav", "media/zaide_16k.wav");
    // 放音设备：置空=复用 alsa_device。同样走 plughw 避开 pulse 冲突。
    playback_device_ = declare_parameter<std::string>("playback_device", "plughw:0,0");
    // 半双工：放音前先把录音流真正 close 掉，播完再重开。
    // voicehat 的 I2S codec 只有一套时钟，全双工实测会互相踩（录到爆音/
    // 放音被截断/偶发 hw_params Invalid argument）。半双工牺牲「边播边听」，
    // 换来稳定：默认开。要全双工（比如播报期间还想采集）设 false。
    half_duplex_ = declare_parameter<bool>("half_duplex", true);
    // 放音结束到重开录音之间的等待（毫秒）。codec 从播放态切回采集态需要
    // 几个 ms 稳定，立刻重开偶发 hw_params 失败；30ms 实测稳。
    half_duplex_reopen_ms_ = static_cast<int>(
      declare_parameter<int64_t>("half_duplex_reopen_ms", 30));
    // 跨进程「借麦克风」服务名。云端 TTS 播报前 data=true 调用（阻塞到
    // 录音真的关了才返回），播完 data=false 交还。置空=不提供服务。
    release_service_ = declare_parameter<std::string>(
      "release_service", "/cerberus/voice/release_mic");
    mode_service_ = declare_parameter<std::string>(
      "mode_service", "/cerberus/mode/set_mode");
    text_topic_ = declare_parameter<std::string>("text_topic", "/cerberus/voice/text");
    // 状态事件话题：{"state":"awake|cmd|idle","text":..,"mode":..}，
    // 供网页语音卡片显状态灯/倒计时/记录。置空=不发。
    status_topic_ = declare_parameter<std::string>(
      "status_topic", "/cerberus/voice/status");
    // 命中指令时额外发一条 {"text":..,"mode":..}，让网页顶部横幅显示
    // 「听到→执行了什么」。与 text_topic 分开：text 是每句原始转写，
    // intent 只在真的触发动作时发。
    intent_topic_ = declare_parameter<std::string>(
      "intent_topic", "/cerberus/voice/intent");
    command_map_ = declare_parameter<std::string>(
      "command_map",
      "急停=estop;紧急停车=estop;停止跟随=idle;取消跟随=idle;别跟了=idle;"
      "取消导航=cancel;停止导航=cancel;停止=idle;停下=idle;停一下=idle;"
      "别动=idle;刹车=idle;停=idle;空闲=idle;待机=idle;跟随=follow;"
      "跟着我=follow;跟着=follow;接管=teleop;遥控=teleop;导航=waypoint;目标点=waypoint");
    poi_prefixes_ = split_list(
      declare_parameter<std::string>("poi_prefixes", "导航到;导航去;带我去;去;到"));
    gateway_state_topic_ = declare_parameter<std::string>(
      "gateway_state_topic", "/cerberus/voice/gateway_state");
    reply_topic_ = declare_parameter<std::string>(
      "reply_topic", "/cerberus/voice/reply");
    test_wav_ = declare_parameter<std::string>("test_wav", "");
    rules_ = cerberus_voice_cpp::parse_command_map(command_map_);
  }

  // ------------------------------------------------------------------ 采集线程

  void capture_loop()
  {
    AlsaCapture capture;
    std::string error;
    bool opened = false;
    int attempt = 0;
    std::vector<int16_t> raw(AsrEngine::kWindowSamples);
    std::vector<float> win(AsrEngine::kWindowSamples);

    while (running_) {
      // ---- 半双工：放音期间独占设备 ----
      // 必须在采集线程里 close：别的线程 snd_pcm_close 一个正在 readi 的
      // 句柄是未定义行为（实测偶发 SIGSEGV）。所以这里只做「等」和「关」，
      // 放音线程负责置标志 + 等 capture_paused_。
      if (half_duplex_) {
        std::unique_lock<std::mutex> lock(capture_mutex_);
        while (running_) {
          // 外部 mute 没收到 false 的兜底（云端进程崩了就永远不通知）
          if (external_hold_ &&
            std::chrono::steady_clock::now() > external_hold_until_)
          {
            external_hold_ = false;
            RCLCPP_WARN(get_logger(), "外部放音占用超时，已自动恢复录音");
            // 【PV-4】外部占用解除，唤醒在 capture_cv_ 上等的放音线程
            capture_cv_.notify_all();
          }
          if (capture_hold_count_ == 0 && !external_hold_) {
            break;
          }
          if (opened) {
            capture.close();
            opened = false;
            RCLCPP_INFO(get_logger(), "录音已暂停（放音占用设备，半双工）");
          }
          capture_paused_ = true;
          capture_cv_.notify_all();
          // 500ms 一轮：等 notify，也等兜底超时到期（wait 本身不会超时触发）
          capture_cv_.wait_for(lock, std::chrono::milliseconds(500));
        }
        capture_paused_ = false;
        if (!running_) {
          return;
        }
      }

      // ---- 打开录音（打不开就 2s 重试，别"假活着"）----
      if (!opened) {
        if (!capture.open(
            alsa_device_, kSampleRate, AsrEngine::kWindowSamples, error))
        {
          if (++attempt == 1 || attempt % 5 == 0) {
            RCLCPP_ERROR(
              get_logger(), "录音设备未就绪（第 %d 次）：%s", attempt, error.c_str());
          }
          std::this_thread::sleep_for(std::chrono::seconds(2));
          continue;
        }
        opened = true;
        capture.set_mic_channel(mic_channel_);
        if (attempt > 0) {
          RCLCPP_INFO(get_logger(), "录音设备就绪（重试 %d 次后）", attempt);
        }
        attempt = 0;
        RCLCPP_INFO(
          get_logger(), "录音已开启：%s 原生 %s/%uch/%uHz -> 输出 %uHz/mono/S16",
          alsa_device_.c_str(), capture.in_format_name(), capture.in_channels(),
          capture.in_rate(), static_cast<unsigned>(kSampleRate));
      }

      level_channel_.store(capture.mic_channel());
      const int got = capture.read(raw.data(), AsrEngine::kWindowSamples);
      if (got == 0) {
        continue;  // 瞬时错误，设备已恢复
      }
      if (got < 0) {
        // 半双工切来切去会让设备偶尔报不可恢复错误；这里不退出线程，
        // 关掉句柄重开一次，真正坏掉时会在 open 那里持续报 ERROR。
        RCLCPP_WARN(
          get_logger(), "录音不可恢复，尝试重开：%s", capture.last_error().c_str());
        capture.close();
        opened = false;
        continue;
      }
      to_float(raw.data(), got, win.data());
      engine_->feed(win.data(), got);
      publish_level();
    }
  }

  // 每秒最多 5 次。走独立话题，不塞进 /cerberus/voice/status ——
  // 那条 status 被 cloud_gateway 和 remote_bridge 当作状态机在用，
  // 混进"只有电平、没有 state"的帧会让它们判成 idle 并误触发。
  //
  // 现场"叫不醒"时就看这个数：
  //   说话时 rms 上不到 0.01  -> 麦克风没收到，gain 再大也没用（查硬件/接法）
  //   能到 0.05+ 但识别不出   -> VAD 门限或模型问题（调 vad_threshold）
  void publish_level()
  {
    const double now = get_clock()->now().seconds();
    if (now - level_sent_at_ < 0.2 || !level_pub_) {
      return;
    }
    level_sent_at_ = now;
    char buf[224];
    std::snprintf(
      buf, sizeof(buf),
      "{\"rms\":%.4f,\"peak\":%.4f,\"dbfs\":%.1f,\"gain\":%.2f,"
      "\"agc\":%.2f,\"agc_on\":%s,\"vad\":%.2f,"
      "\"device\":\"%s\",\"ch\":%d}",
      level_rms_, level_peak_, level_dbfs_, gain_,
      capture_agc_enabled_ ? agc_gain_ : 1.0f,
      capture_agc_enabled_ ? "true" : "false",
      vad_threshold_, alsa_device_.c_str(), level_channel_.load());
    std_msgs::msg::String msg;
    msg.data = buf;
    level_pub_->publish(msg);
  }

  // ------------------------------------------------------------------ 离线自检线程

  // 把 wav 喂进与实时完全相同的链路（feed 之后同一识别/意图路径），
  // 排空后 shutdown。识别文本发 text_topic，命中关键词真的调 mode_service。
  void wav_test_loop()
  {
    cerberus_voice_cpp::WavPcm wav;
    try {
      wav = cerberus_voice_cpp::read_wav_pcm(test_wav_);
    } catch (const std::exception & exc) {
      RCLCPP_ERROR(get_logger(), "test_wav：%s", exc.what());
      rclcpp::shutdown();
      return;
    }
    if (wav.sample_rate != kSampleRate || wav.channels != 1 || wav.bits != 16) {
      RCLCPP_ERROR(
        get_logger(), "test_wav 需 16k/mono/16bit，实际 %uHz/%uch/%ubit",
        wav.sample_rate, wav.channels, wav.bits);
      rclcpp::shutdown();
      return;
    }
    RCLCPP_INFO(
      get_logger(), "[test] 喂入 %s：%.1fs", test_wav_.c_str(),
      wav.samples.size() / static_cast<double>(kSampleRate));
    std::vector<int16_t> raw(AsrEngine::kWindowSamples);
    std::vector<float> win(AsrEngine::kWindowSamples);
    for (size_t off = 0; off < wav.samples.size() && running_; off += AsrEngine::kWindowSamples) {
      const size_t take = std::min<size_t>(AsrEngine::kWindowSamples, wav.samples.size() - off);
      std::copy_n(wav.samples.begin() + off, take, raw.begin());
      to_float(raw.data(), static_cast<int>(take), win.data());
      engine_->feed(win.data(), static_cast<int>(take));
      // 让识别线程跟上，避免 pending_ 无限堆
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    engine_->flush();
    // 等到「引擎无排队/无解码」且「results_ 已被主线程 drain 空」（最多 10s）。
    // 少了后半句会在尾句刚解码完还没发布时提前退出；少了前半句会在
    // 尾句还在解码时误判空闲（都是丢最后一句）。
    for (int i = 0; i < 200 && running_; ++i) {
      bool drained;
      {
        std::lock_guard<std::mutex> l(result_mutex_);
        drained = results_.empty();
      }
      if (engine_->idle() && drained) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    RCLCPP_INFO(get_logger(), "[test] 完成，退出");
    rclcpp::shutdown();
  }

  // 顺便统计原始（未乘 gain）的 RMS 与峰值。
  // 电平要在乘 gain 之前统计，否则面板上调 gain 会让数字跟着变，
  // 看不出"麦克风本来收到多少"，没法判断是麦太小还是 gain 不够。
  // 软限幅：正常区间线性，接近满幅时平滑压缩，避免硬削顶把 ASR 弄坏。
  static float soft_clip(float x)
  {
    const float knee = 0.85f;
    if (x > knee) {
      return knee + (1.0f - knee) * std::tanh((x - knee) / (1.0f - knee));
    }
    if (x < -knee) {
      return -knee - (1.0f - knee) * std::tanh((-x - knee) / (1.0f - knee));
    }
    return x;
  }

  void to_float(const int16_t * in, int n, float * out)
  {
    double acc = 0.0;
    int peak = 0;
    for (int i = 0; i < n; ++i) {
      const int v = in[i];
      acc += static_cast<double>(v) * v;
      const int a = v < 0 ? -v : v;
      if (a > peak) {
        peak = a;
      }
    }
    const float raw_rms = (n > 0) ?
      static_cast<float>(std::sqrt(acc / n) / 32768.0) : 0.0f;
    const float raw_peak = static_cast<float>(peak) / 32768.0f;
    if (n > 0) {
      // 电平统计保持“未乘软件 gain”的原始值，方便判断是麦太小还是增益问题。
      level_rms_ = raw_rms;
      level_peak_ = raw_peak;
      level_dbfs_ = 20.0f * std::log10(std::max(level_rms_, 1e-6f));
    }

    // 采集 AGC：只在有人声能量时慢慢抬增益，安静时回落到基础增益，
    // 避免底噪被长期放大后触发 VAD/ASR 幻听；大声时快速压低，配合软限幅防削顶。
    if (capture_agc_enabled_ && n > 0) {
      const float base_rms = raw_rms * std::max(gain_, 0.01f);
      if (raw_rms > agc_noise_floor_ && agc_target_rms_ > 0.0f) {
        float desired = agc_target_rms_ / base_rms;
        desired = std::max(agc_min_gain_, std::min(agc_max_gain_, desired));
        const float alpha = (desired < agc_gain_) ? 0.35f : 0.05f;
        agc_gain_ += alpha * (desired - agc_gain_);
      } else {
        // 静音段缓慢松回 1.0，不把噪声底一直抬着；放慢到约 3s 时间常数，
        // 正常说话的气口/短停顿不会把刚抬上去的增益又放掉。
        agc_gain_ += 0.01f * (1.0f - agc_gain_);
        if (agc_gain_ > 1.0f && agc_gain_ < 1.01f) {
          agc_gain_ = 1.0f;
        }
      }
    }
    const float eff_gain = gain_ * (capture_agc_enabled_ ? agc_gain_ : 1.0f);
    for (int i = 0; i < n; ++i) {
      out[i] = soft_clip(static_cast<float>(in[i]) / 32768.0f * eff_gain);
    }
  }

  // ------------------------------------------------------------------ 唤醒 / 应答 / 状态

  // 文本是否命中唤醒词（主词 + 别名，包含即算）。
  bool is_wake(const std::string & text) const
  {
    if (!wake_word_.empty() && text.find(wake_word_) != std::string::npos) {
      return true;
    }
    for (const auto & alias : wake_aliases_) {
      if (text.find(alias) != std::string::npos) {
        return true;
      }
    }
    return false;
  }

  // 对 PCM 做软件增益 + 软限幅（唤醒提示音和应答音共用思路）。
  static void apply_pcm_gain(std::vector<int16_t> & samples, float gain_db)
  {
    if (gain_db == 0.0f || samples.empty()) {
      return;
    }
    const float g = std::pow(10.0f, gain_db / 20.0f);
    for (auto & s : samples) {
      float x = static_cast<float>(s) / 32768.0f * g;
      x = soft_clip(x);
      long v = std::lround(x * 32767.0f);
      v = std::max(-32768L, std::min(32767L, v));
      s = static_cast<int16_t>(v);
    }
  }

  // 把应答提示音读进内存（16k/mono/S16）。读不到只记一条 WARN，
  // reply_samples_ 留空 = 唤醒时不出声，功能不受影响。
  void load_reply_sound()
  {
    if (reply_wav_.empty()) {
      return;
    }
    std::string path = reply_wav_;
    if (!path.empty() && path[0] != '/') {
      // 相对路径按包 share 目录解析（install 后 media/ 在那儿）
      try {
        path = ament_index_cpp::get_package_share_directory("cerberus_voice_cpp") + "/" + path;
      } catch (const std::exception &) {
        // 拿不到 share（开发态直接在 src 跑）就退回原相对路径
      }
    }
    try {
      auto wav = cerberus_voice_cpp::read_wav_pcm(path);
      if (wav.sample_rate == kSampleRate && wav.channels == 1 && wav.bits == 16) {
        reply_samples_ = std::move(wav.samples);
        apply_pcm_gain(reply_samples_, reply_gain_db_);
        RCLCPP_INFO(get_logger(), "应答提示音已加载：%s（%.1fs，增益 %.1fdB）",
          path.c_str(), reply_samples_.size() / static_cast<double>(kSampleRate),
          reply_gain_db_);
      } else {
        RCLCPP_WARN(get_logger(), "应答提示音需 16k/mono/16bit，实际 %uHz/%uch/%ubit，忽略",
          wav.sample_rate, wav.channels, wav.bits);
      }
    } catch (const std::exception & exc) {
      RCLCPP_WARN(get_logger(), "应答提示音读不到（唤醒时不出声）：%s", exc.what());
    }
  }

  // 唤醒后请求播「在的」：只入队，实际播放放音线程做（别卡 executor）。
  void request_reply()
  {
    if (reply_samples_.empty()) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(reply_mutex_);
      reply_pending_ = true;
    }
    reply_cv_.notify_one();
  }

  void reply_loop()
  {
    const std::string dev = playback_device_.empty() ? alsa_device_ : playback_device_;
    while (true) {
      {
        std::unique_lock<std::mutex> lock(reply_mutex_);
        reply_cv_.wait(lock, [this] {return !running_ || reply_pending_; });
        if (!running_) {
          return;
        }
        // 攒在同一批里的重复唤醒合并成一次播放，别连播两遍
        reply_pending_ = false;
      }

      // 半双工：请求采集线程让出设备并等它确认已 close。
      // capture_hold_count_ 用计数而不是布尔：云端 TTS 也可能同时占用，
      // 任一方释放都不该让录音提前重开。
      // 另外要等 external_hold_ 为假：云端正拿着喇叭播报时，本节点不能
      // 再开一条放音流上去（同一 I2S codec，会互相踩）。谁先拿到谁先播，
      // 后到的在条件变量上排队。
      if (half_duplex_) {
        {
          std::unique_lock<std::mutex> lock(capture_mutex_);
          ++capture_hold_count_;
          capture_cv_.notify_all();
          // 【PV-4】等录音真的关掉（capture_paused_），且等外部占用（云端 TTS）
          // 释放。只查 capture_paused_ 不够：采集线程在 external_hold_ 时也会
          // 置 capture_paused_=true，导致两边同时开 I2S 放音互相踩（爆音/截断）。
          // 外部占用有 30s 兜底超时，不会永久阻塞。
          capture_cv_.wait(lock, [this] {
            return !running_ || (capture_paused_ && !external_hold_);
          });
          if (!running_) {
            if (capture_hold_count_ > 0) {
              --capture_hold_count_;
            }
            return;
          }
        }
      }

      // 每次播放现开现关：常驻放音流会把它钉在播放态。
      {
        AlsaPlayback playback;
        std::string error;
        if (!playback.open(dev, kSampleRate, error)) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000, "放音设备打开失败（应答无声）：%s",
            error.c_str());
        } else if (!playback.play(
            reply_samples_.data(), static_cast<uint32_t>(reply_samples_.size())))
        {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000, "播放应答失败：%s",
            playback.last_error().c_str());
        }
      }  // 析构即 close，把放音句柄彻底释放

      if (half_duplex_) {
        // codec 从播放态切回采集态需要几 ms 稳定，立刻重开偶发 hw_params 失败
        if (half_duplex_reopen_ms_ > 0) {
          std::this_thread::sleep_for(std::chrono::milliseconds(half_duplex_reopen_ms_));
        }
        std::lock_guard<std::mutex> lock(capture_mutex_);
        if (capture_hold_count_ > 0) {
          --capture_hold_count_;
        }
        capture_cv_.notify_all();
      }
    }
  }

  // 网关状态（thinking/speaking）：云端处理/播报期间通过 status 上报，
  // 但不覆盖唤醒窗口状态，也不重置语音节点自己的会话超时。
  void on_gateway_state(const std_msgs::msg::String & msg)
  {
    try {
      const auto j = nlohmann::json::parse(msg.data);
      const std::string state = j.value("state", "");
      if (state == "thinking") {
        publish_status("thinking", j.value("text", ""), "", 0.0f);
      } else if (state == "speaking") {
        publish_status("speaking", j.value("text", ""), "", 0.0f);
      }
    } catch (const std::exception &) {
      // 坏 JSON 忽略，不影响主状态机
    }
  }

  // 云端回复到达：说明这句话已经被处理，重置会话容错计数并延长会话窗口。
  void on_voice_reply(const std_msgs::msg::String & msg)
  {
    try {
      const auto j = nlohmann::json::parse(msg.data);
      if (!j.is_object()) {
        return;
      }
      const std::string source = j.value("source", "cloud");
      // 网页人工播报（source=web）不应延长/影响语音会话
      if (source == "web") {
        return;
      }
      session_misses_ = 0;
      if (j.value("end_session", false)) {
        window_open_ = false;
        publish_status("idle", "", "", 0.0f);
        return;
      }
      if (window_open_) {
        const float win = effective_window_s();
        window_until_ = std::chrono::steady_clock::now() +
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<float>(win));
        publish_status("awake", "", "", win);
      }
    } catch (const std::exception &) {
      // 坏 JSON 忽略
    }
  }

  float effective_window_s() const
  {
    return session_window_ > 0.0f ? session_window_ :
           (wake_window_ > 0.0f ? wake_window_ : 6.0f);
  }

  // 状态事件：awake（刚唤醒，带窗口秒数）/ cmd（执行了指令）/ consult（窗口内
  // 说了非指令，转云端）/ thinking / speaking / idle（窗口关）。
  // extra 是可选的附加 JSON 字段，例如云端应答时带 "src":"cloud","ok":true。
  void publish_status(const std::string & state, const std::string & text,
    const std::string & mode, float window, const std::string & extra = "")
  {
    if (!status_pub_) {
      return;
    }
    std_msgs::msg::String msg;
    msg.data = "{\"state\":\"" + state + "\",\"text\":\"" + json_escape(text) +
      "\",\"mode\":\"" + mode + "\",\"window\":" + std::to_string(window) +
      ",\"ts\":" + std::to_string(get_clock()->now().seconds()) +
      (extra.empty() ? "" : "," + extra) + "}";
    status_pub_->publish(msg);
  }

  // ------------------------------------------------------------------ 识别线程

  void recognize_loop()
  {
    std::vector<float> segment;
    while (engine_->wait_segment(segment, running_)) {
      // 无论走哪个分支，出队的那句都要销账，否则 idle() 永远不空闲
      struct DoneGuard
      {
        explicit DoneGuard(AsrEngine & e): engine(e) {}
        ~DoneGuard() {engine.segment_done();}
        AsrEngine & engine;
      } done(*engine_);
      if (segment.size() < static_cast<size_t>(kSampleRate * 0.2)) {
        continue;  // <0.2s 的咳嗽/关门声不值得解码
      }
      const std::string text = engine_->decode(segment);
      if (text.empty()) {
        continue;  // VAD 偶尔切出纯噪声
      }
      std::lock_guard<std::mutex> lock(result_mutex_);
      results_.push_back(text);
    }
  }

  // ------------------------------------------------------------------ 意图执行（主线程）

  // 唤醒窗口状态机。每拍（50ms）先判窗口超时，再逐条处理新识别文本：
  //   命中唤醒词            -> 开窗 + 播「在的」+ status=awake（本句若还带指令则顺带执行）
  //   窗口内 + 命中指令      -> 执行 + 关窗 + status=cmd
  //   窗口内 + 没命中        -> 保持开窗（允许重试），只转写
  //   窗口外 + 非唤醒        -> 只转写不动作（防常开误触发）
  //   唤醒词整体关闭          -> 退回「听到指令即执行」（无麦测试/单人场景）
  void drain_results()
  {
    std::deque<std::string> batch;
    {
      std::lock_guard<std::mutex> lock(result_mutex_);
      batch.swap(results_);
    }

    // 窗口超时：没人下指令就收回，避免后续闲聊被当指令
    if (window_open_ && std::chrono::steady_clock::now() > window_until_) {
      window_open_ = false;
        session_misses_ = 0;
        RCLCPP_INFO(get_logger(), "会话窗口超时，回到待唤醒");
      publish_status("idle", "", "", 0.0f);
    }

    const bool wake_enabled = !wake_word_.empty() || !wake_aliases_.empty();

    for (const auto & text : batch) {
      std_msgs::msg::String msg;
      msg.data = text;
      text_pub_->publish(msg);  // 原始转写始终上行（云端推荐 API 挂这个）
      RCLCPP_INFO(get_logger(), "听到：%s", text.c_str());

      const std::string mode = cerberus_voice_cpp::match_intent(rules_, text);

      // 关闭唤醒：听到指令即执行（老行为）
      if (!wake_enabled) {
        if (!mode.empty()) {
          fire_intent(text, mode);
        }
        continue;
      }

      // 点位导航优先于模式切换：「导航到柜台」里的"导航"会命中 waypoint 规则，
      // 但用户真正想要的是到那个点，所以先查点位。
      const std::string poi_target =
        cerberus_voice_cpp::match_poi_target(text, poi_prefixes_);

      if (is_wake(text)) {
        // 唤醒：开窗、应答、上报。若这句连指令一起说了（「乐乐跟随」）就地执行。
        open_window();
        if (!poi_target.empty()) {
          fire_goto_poi(text, poi_target);
        } else if (!mode.empty()) {
          fire_intent(text, mode);
        }
        continue;
      }

      if (window_open_) {
        if (!poi_target.empty()) {
          fire_goto_poi(text, poi_target);
          session_misses_ = 0;
          window_until_ = std::chrono::steady_clock::now() +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
              std::chrono::duration<float>(effective_window_s()));
          publish_status("awake", "", "", effective_window_s());
        } else if (!mode.empty()) {
          fire_intent(text, mode);
          session_misses_ = 0;
          window_until_ = std::chrono::steady_clock::now() +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
              std::chrono::duration<float>(effective_window_s()));
          publish_status("awake", "", "", effective_window_s());
        } else {
          // 窗口内说了不像指令的话：多半是咨询。上报 consult 给云端网关，
          // 保持开窗（用户还能接着说）。连续多次都没结果则主动收尾。
          ++session_misses_;
          if (session_max_misses_ > 0 && session_misses_ >= session_max_misses_) {
            session_misses_ = 0;
            window_open_ = false;
            RCLCPP_INFO(get_logger(), "连续未识别，结束本次会话");
            publish_status("idle", "", "", 0.0f);
          } else {
            window_until_ = std::chrono::steady_clock::now() +
              std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<float>(effective_window_s()));
            publish_status("consult", text, "", effective_window_s());
          }
        }
      }
      // 窗口外且非唤醒：只转写，不动作
    }
  }

  void open_window()
  {
    window_open_ = true;
    session_misses_ = 0;
    const float win = effective_window_s();
    window_until_ = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<float>(win));
    request_reply();
    RCLCPP_INFO(get_logger(), "唤醒！开会话窗口 %.1fs", win);
    publish_status("awake", "", "", win);
  }

  // 语音导航到点位：把「去柜台」变成 nav.goto_poi 命令。
  // 走 MQTT 命令通道而不是直接调 Nav2：和网页点「下发目标」同一条路径，
  // 这样急停锁存/仲裁/ACK 全都复用，不会出现"语音能绕过急停"。
  void fire_goto_poi(const std::string & text, const std::string & poi_name)
  {
    if (!cmd_pub_) {
      RCLCPP_WARN(get_logger(), "导航命令通道未就绪，忽略「去%s」", poi_name.c_str());
      return;
    }
    const std::string msg_id = "voice-" + std::to_string(++poi_seq_);
    // 与网页 /api/command 发的 envelope 完全同构，桥那边才能走同一条解析路径
    const std::string env =
      std::string("{\"msg_id\":\"") + msg_id + "\""
      + ",\"ts\":" + std::to_string(get_clock()->now().seconds())
      + ",\"ttl_ms\":5000,\"priority\":2"
      + ",\"command_type\":\"nav.goto_poi\""
      + ",\"task_id\":\"voice-"
      + std::to_string(static_cast<long>(get_clock()->now().seconds()) % 100000) + "\""
      + ",\"payload\":{\"name\":\"" + json_escape(poi_name) + "\"}}";
    std_msgs::msg::String msg;
    msg.data = env;
    cmd_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "语音导航：%s -> 点位「%s」", text.c_str(), poi_name.c_str());
    publish_status("cmd", text, "nav.goto_poi", 0.0f);
  }

  // 上报意图 + 执行切模式。先上报再执行：即便 mode_service 不在线，
  // 网页/云端也能看到「听到了哪条指令」。
  void fire_intent(const std::string & text, const std::string & mode)
  {
    std_msgs::msg::String intent;
    intent.data = "{\"text\":\"" + json_escape(text) + "\",\"mode\":\"" + mode + "\"}";
    intent_pub_->publish(intent);
    publish_status("cmd", text, mode, 0.0f);
    if (mode == "cancel") {
      // 本地取消导航：同样走 remote_bridge 的命令信封
      if (cmd_pub_) {
        const std::string msg_id = "voice-" + std::to_string(++poi_seq_);
        const std::string env =
          std::string("{\"msg_id\":\"") + msg_id + "\""
          + ",\"ts\":" + std::to_string(get_clock()->now().seconds())
          + ",\"ttl_ms\":5000,\"priority\":2"
          + ",\"command_type\":\"nav.cancel\""
          + ",\"task_id\":\"voice-cancel\""
          + ",\"payload\":{}}";
        std_msgs::msg::String msg;
        msg.data = env;
        cmd_pub_->publish(msg);
        RCLCPP_INFO(get_logger(), "语音取消导航：%s", text.c_str());
      }
      return;
    }
    request_mode(mode, text);  // 一句话只执行第一条命中，避免「停止跟随」双触发
  }

  void request_mode(const std::string & mode, const std::string & heard)
  {
    if (!mode_client_->service_is_ready()) {
      RCLCPP_WARN(
        get_logger(), "模式服务 %s 不在线，忽略语音指令（%s -> %s）",
        mode_service_.c_str(), heard.c_str(), mode.c_str());
      return;
    }
    auto request = std::make_shared<cerberus_msgs::srv::SetMode::Request>();
    request->mode = mode;
    // vision_enabled 不显式设置：mode_manager 按 auto_vision 联动，语音只表态「要哪个模式」
    RCLCPP_INFO(get_logger(), "语音执行：%s -> mode=%s", heard.c_str(), mode.c_str());
    mode_client_->async_send_request(
      request,
      [this, mode](rclcpp::Client<cerberus_msgs::srv::SetMode>::SharedFuture future) {
        const auto response = future.get();
        if (response->success) {
          RCLCPP_INFO(get_logger(), "模式切换成功：%s", response->message.c_str());
        } else {
          RCLCPP_WARN(
            get_logger(), "模式切换被拒（%s）：%s", mode.c_str(), response->message.c_str());
        }
      });
  }

  // ------------------------------------------------------------------ 成员

  // 参数
  std::string model_path_, tokens_path_, vad_path_, alsa_device_;
  // 麦克风声道：-1=自动挑能量最大的一路，>=0=固定。voicehat 只有一路接了麦。
  int mic_channel_{-1};
  // 采集线程实际选中的声道（面板/诊断用）
  std::atomic<int> level_channel_{-1};
  std::string wake_word_, mode_service_, text_topic_, intent_topic_, status_topic_;
  std::string command_map_, test_wav_, reply_wav_, playback_device_;
  std::string gateway_state_topic_, reply_topic_;
  std::vector<std::string> wake_aliases_;
  int num_threads_{1};
  float vad_threshold_{0.5f}, min_silence_{0.5f}, max_speech_{8.0f}, gain_{1.0f};
  // 实时电平（乘 gain 前统计），供面板显示麦克风是否真的收到声音
  float level_rms_{0.0f}, level_peak_{0.0f}, level_dbfs_{-120.0f};
  double level_sent_at_{0.0};
  bool capture_agc_enabled_{true};
  float agc_target_rms_{0.06f}, agc_max_gain_{2.2f}, agc_min_gain_{0.7f};
  float agc_noise_floor_{0.006f};
  float agc_gain_{1.0f};
  float reply_gain_db_{3.0f};
  float wake_window_{6.0f};
  float session_window_{30.0f};
  int session_max_misses_{2};
  int session_misses_{0};
  bool half_duplex_{true};
  int half_duplex_reopen_ms_{30};
  std::string release_service_;
  std::vector<CommandRule> rules_;
  // 「去柜台」这类导航到点位的触发前缀。只在唤醒窗口内生效。
  std::vector<std::string> poi_prefixes_;

  std::unique_ptr<AsrEngine> engine_;
  std::atomic_bool running_{false};
  std::thread feeder_thread_, recognize_thread_, reply_thread_;  // feeder = 采集或自检

  // ---- 半双工：录音设备借用协议 ----
  // 录音句柄只归采集线程所有（别的线程 close 正在 readi 的句柄是 UB）。
  // 想用喇叭的线程（本节点的应答播放、以及外部的云端 TTS）通过这两个
  // 机制请求让出：
  //   capture_hold_count_ > 0  进程内请求（应答播放自己 +1/-1）
  //   external_hold_           跨进程请求（云端 TTS 通过服务/topic 设置）
  // 采集线程看到任一非零就 close 录音并置 capture_paused_，请求方等它置位。
  std::mutex capture_mutex_;
  std::condition_variable capture_cv_;
  int capture_hold_count_{0};
  bool capture_paused_{false};
  // 外部占用：带超时兜底（云端进程崩了就永远不发"释放"，不能一直聋）
  bool external_hold_{false};
  std::chrono::steady_clock::time_point external_hold_until_{};

  std::mutex result_mutex_;
  std::deque<std::string> results_;

  // 唤醒窗口状态（只主线程碰，无需加锁）
  bool window_open_{false};
  std::chrono::steady_clock::time_point window_until_{};

  // 应答放音：主线程入队，reply_loop 线程消费（播「在的」不卡 executor）
  std::vector<int16_t> reply_samples_;
  std::mutex reply_mutex_;
  std::condition_variable reply_cv_;
  bool reply_pending_{false};

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr text_pub_, intent_pub_, status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_pub_;   // 本地命令（语音导航）
  std::atomic<unsigned long> poi_seq_{0};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr level_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gateway_state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr reply_sub_;
  rclcpp::Client<cerberus_msgs::srv::SetMode>::SharedPtr mode_client_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr release_srv_;
  rclcpp::TimerBase::SharedPtr drain_timer_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<VoiceControlNode>());
  } catch (const std::exception & exc) {
    RCLCPP_FATAL(rclcpp::get_logger("voice_control_node"), "启动失败：%s", exc.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
