#include "cerberus_voice_cpp/asr_engine.hpp"

#include <stdexcept>
#include <utility>

#include "cerberus_voice_cpp/command_map.hpp"  // strip()

namespace cerberus_voice_cpp
{

AsrEngine::AsrEngine(const AsrOptions & options)
: options_(options)
{
  // = {} 把其余子模型指针全置空，只填 sense_voice（POD struct 零初始化）
  SherpaOnnxOfflineRecognizerConfig config = {};
  config.model_config.sense_voice.model = options_.model_path.c_str();
  config.model_config.sense_voice.language = "auto";
  config.model_config.sense_voice.use_itn = 1;
  config.model_config.tokens = options_.tokens_path.c_str();
  config.model_config.num_threads = options_.num_threads;
  config.model_config.provider = "cpu";
  recognizer_ = SherpaOnnxCreateOfflineRecognizer(&config);
  if (!recognizer_) {
    throw std::runtime_error("创建 SenseVoice 识别器失败：" + options_.model_path);
  }

  SherpaOnnxVadModelConfig vad_config = {};
  vad_config.silero_vad.model = options_.vad_model.c_str();
  vad_config.silero_vad.threshold = options_.vad_threshold;
  vad_config.silero_vad.min_silence_duration = options_.min_silence_duration;
  vad_config.silero_vad.min_speech_duration = 0.25f;
  vad_config.silero_vad.max_speech_duration = options_.max_speech_duration;
  vad_config.silero_vad.window_size = options_.vad_window_samples;
  vad_config.sample_rate = options_.sample_rate;
  vad_config.num_threads = 1;
  vad_config.provider = "cpu";
  // 60s 环形缓冲：识别线程偶尔卡一下也不丢句
  vad_ = SherpaOnnxCreateVoiceActivityDetector(&vad_config, 60.0f);
  if (!vad_) {
    SherpaOnnxDestroyOfflineRecognizer(recognizer_);
    recognizer_ = nullptr;
    throw std::runtime_error("创建 Silero VAD 失败：" + options_.vad_model);
  }
}

AsrEngine::~AsrEngine()
{
  if (vad_) {
    SherpaOnnxDestroyVoiceActivityDetector(vad_);
  }
  if (recognizer_) {
    SherpaOnnxDestroyOfflineRecognizer(recognizer_);
  }
}

void AsrEngine::feed(const float * samples, int32_t n)
{
  SherpaOnnxVoiceActivityDetectorAcceptWaveform(vad_, samples, n);
  std::lock_guard<std::mutex> lock(segment_mutex_);
  drain_vad_locked();
  segment_cv_.notify_one();
}

void AsrEngine::flush()
{
  SherpaOnnxVoiceActivityDetectorFlush(vad_);
  std::lock_guard<std::mutex> lock(segment_mutex_);
  drain_vad_locked();
  segment_cv_.notify_all();
}

void AsrEngine::stop()
{
  // 【PV-2】只唤醒等待者，不碰 VAD/recognizer 句柄（它们由各自线程独占）。
  std::lock_guard<std::mutex> lock(segment_mutex_);
  segment_cv_.notify_all();
}

void AsrEngine::drain_vad_locked()
{
  // VAD 内部缓冲有限（60s），已完成的段必须及时搬走
  while (!SherpaOnnxVoiceActivityDetectorEmpty(vad_)) {
    const SherpaOnnxSpeechSegment * seg = SherpaOnnxVoiceActivityDetectorFront(vad_);
    pending_.emplace_back(seg->samples, seg->samples + seg->n);
    ++busy_;  // 排队即计入，直到 segment_done() 才减——idle() 才不会提前判空闲
    SherpaOnnxDestroySpeechSegment(seg);
    SherpaOnnxVoiceActivityDetectorPop(vad_);
  }
}

bool AsrEngine::wait_segment(std::vector<float> & out, const std::atomic_bool & running)
{
  std::unique_lock<std::mutex> lock(segment_mutex_);
  segment_cv_.wait(lock, [this, &running] {return !running || !pending_.empty(); });
  if (pending_.empty()) {  // running==false 被唤醒
    return false;
  }
  out = std::move(pending_.front());
  pending_.pop_front();
  // 注意：busy_ 不减——从"排队"转成"解码中"，仍算未空闲，
  // 直到调用方处理完调 segment_done()。
  return true;
}

void AsrEngine::segment_done()
{
  --busy_;
}

std::string AsrEngine::decode(const std::vector<float> & segment)
{
  const SherpaOnnxOfflineStream * stream = SherpaOnnxCreateOfflineStream(recognizer_);
  SherpaOnnxAcceptWaveformOffline(
    stream, options_.sample_rate, segment.data(), static_cast<int32_t>(segment.size()));
  SherpaOnnxDecodeOfflineStream(recognizer_, stream);
  const SherpaOnnxOfflineRecognizerResult * result =
    SherpaOnnxGetOfflineStreamResult(stream);
  std::string text = (result && result->text) ? strip(result->text) : std::string();
  SherpaOnnxDestroyOfflineRecognizerResult(result);
  SherpaOnnxDestroyOfflineStream(stream);
  return text;
}

}  // namespace cerberus_voice_cpp
