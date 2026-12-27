// ASR 引擎：Silero VAD + SenseVoice 的 RAII 封装（纯 C API）。
//
// 内部两条职责，用「语音段队列」解耦成生产者/消费者：
//   生产者线程：feed()  —— 喂 PCM 给 VAD，切出的整句排队
//   消费者线程：wait_segment() 取句 + decode() 识别成文本
// 队列自带锁；两个 sherpa 句柄各自只被一侧线程碰到，互不争锁。
//
// 为什么用 C API 而不是 cxx-api：pip sherpa_onnx 2.0.3 自带的 cxx-api.h
// 里 std::string 版 config 与 .so 的转换函数 ABI 不合，Create 直接
// SIGSEGV；C 层 POD struct 稳定（Python 绑定走的也是这层）。
#ifndef CERBERUS_VOICE__ASR_ENGINE_HPP_
#define CERBERUS_VOICE__ASR_ENGINE_HPP_

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include "sherpa-onnx/c-api/c-api.h"

namespace cerberus_voice_cpp
{

struct AsrOptions
{
  // SenseVoice
  std::string model_path;
  std::string tokens_path;
  int num_threads = 1;
  // Silero VAD
  std::string vad_model;
  float vad_threshold = 0.5f;
  float min_silence_duration = 0.5f;
  float max_speech_duration = 8.0f;
  // 音频格式（当前实现固定 16k 单声道，VAD 窗口 512 样本 = 32ms）
  int sample_rate = 16000;
  int vad_window_samples = 512;
};

class AsrEngine
{
public:
  // 构造即加载模型（首次 ~2s，失败抛 std::runtime_error）。
  explicit AsrEngine(const AsrOptions & options);
  ~AsrEngine();
  AsrEngine(const AsrEngine &) = delete;
  AsrEngine & operator=(const AsrEngine &) = delete;

  static constexpr int kWindowSamples = 512;

  // ---- 生产者侧（喂音频的线程调用）----
  // float 样本范围 ±1.0。feed 只被一个线程调用（VAD 句柄不加锁）。
  void feed(const float * samples, int32_t n);
  // 输入结束：把 VAD 里悬着的尾句挤进队列。
  void flush();

  // 【PV-2】关停用：唤醒阻塞在 wait_segment() 的识别线程。
  // 调用方应先置 running=false，再调用本函数，最后 join 识别线程，
  // 否则 wait_segment 可能永久阻塞在 segment_cv_.wait()。
  void stop();

  // ---- 消费者侧（识别线程调用）----
  // 阻塞等一句完整语音；running 变 false 且队列空时返回 false。
  // 取出即计入 busy（解码中），需在处理完后调 segment_done()。
  bool wait_segment(std::vector<float> & out, const std::atomic_bool & running);
  // 把一句语音解码成文本（去首尾空白；纯噪声返回空串）。
  std::string decode(const std::vector<float> & segment);
  // 标记 wait_segment 取出的那句已处理完（无论解码结果）。
  void segment_done();
  // 队列空且无在解码的句子 = 空闲。离线自检据此判断"全部喂完且都解码完"，
  // 否则会在尾句还没出结果时误判空闲提前退出。
  bool idle() const {return busy_.load() == 0;}

private:
  void drain_vad_locked();  // 把 VAD 里已完成的段搬进队列（调用方持 segment_mutex_）

  const AsrOptions options_;
  const SherpaOnnxOfflineRecognizer * recognizer_{nullptr};
  const SherpaOnnxVoiceActivityDetector * vad_{nullptr};

  std::mutex segment_mutex_;
  std::condition_variable segment_cv_;
  std::deque<std::vector<float>> pending_;
  // 排队中 + 解码中的句子数（idle() 用）
  std::atomic<int> busy_{0};
};

}  // namespace cerberus_voice_cpp

#endif  // CERBERUS_VOICE__ASR_ENGINE_HPP_
