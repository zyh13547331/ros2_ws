// 音频播放实现。1:1 移植自 cloud_gateway_node.py 的
// _tts_wav / _tts_edge / _tts_espeak / _run_ffmpeg / _aplay /
// _play_b64 / _play_file / _acquire_mic / _release_mic / _call_release。
#include "cerberus_cloud_cpp/audio_player.hpp"

#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <csignal>
#include <future>
#include <poll.h>

#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace cerberus_cloud_cpp
{
namespace
{
// 静默执行外部命令，返回 exit code；找不到可执行文件返回 -1，超时返回 -2。
// 用 fork/exec 而不是 system()：需要同时拿到 stdout/stderr 用于诊断，
// 且要能设超时（edge-tts 卡住会把整条播报链路堵死）。
int run_command(
  const std::vector<std::string> & argv, int timeout_s,
  std::string * stderr_out = nullptr)
{
  int out_pipe[2];
  int err_pipe[2];
  if (pipe(out_pipe) != 0 || pipe(err_pipe) != 0) {
    return -1;
  }
  const pid_t pid = fork();
  if (pid < 0) {
    close(out_pipe[0]);
    close(out_pipe[1]);
    close(err_pipe[0]);
    close(err_pipe[1]);
    return -1;
  }
  if (pid == 0) {
    // 子进程
    dup2(out_pipe[1], STDOUT_FILENO);
    dup2(err_pipe[1], STDERR_FILENO);
    close(out_pipe[0]);
    close(out_pipe[1]);
    close(err_pipe[0]);
    close(err_pipe[1]);
    std::vector<char *> args;
    args.reserve(argv.size() + 1);
    for (const auto & a : argv) {
      args.push_back(const_cast<char *>(a.c_str()));
    }
    args.push_back(nullptr);
    execvp(args[0], args.data());
    _exit(127);
  }

  close(out_pipe[1]);
  close(err_pipe[1]);

  // 【SV-3】用 poll 同时读 stdout/stderr，并在同一循环里 waitpid(WNOHANG)
  // 判存活，超时到 deadline 就 kill。旧实现先阻塞 read(stderr) 到 EOF，
  // 子进程一旦卡住（如 ALSA 被占）stderr 不 EOF，超时永远不生效；
  // 且 stdout 不读会被写满 64KB 缓冲导致子进程阻塞。
  std::string err;
  char buf[512];
  bool out_open = true;
  bool err_open = true;
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::seconds(timeout_s);
  int status = 0;
  bool reaped = false;

  while (true) {
    // 先检查子进程是否已退出
    const pid_t r = waitpid(pid, &status, WNOHANG);
    if (r == pid) {
      reaped = true;
      break;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      break;
    }
    if (!out_open && !err_open) {
      // 两路管道都关闭但子进程还没退出：短睡避免忙等（deadline 兜底）
      usleep(10 * 1000);
      continue;
    }
    struct pollfd fds[2];
    int nfds = 0;
    int out_idx = -1;
    int err_idx = -1;
    if (out_open) {
      out_idx = nfds;
      fds[nfds].fd = out_pipe[0];
      fds[nfds].events = POLLIN | POLLHUP;
      ++nfds;
    }
    if (err_open) {
      err_idx = nfds;
      fds[nfds].fd = err_pipe[0];
      fds[nfds].events = POLLIN | POLLHUP;
      ++nfds;
    }
    const int pr = poll(fds, nfds, 50);
    if (pr <= 0) {
      continue;
    }
    if (out_idx >= 0 && (fds[out_idx].revents & (POLLIN | POLLHUP | POLLERR))) {
      const ssize_t n = read(out_pipe[0], buf, sizeof(buf));
      if (n > 0) {
        // stdout 直接丢弃（避免管道写满阻塞），但不关闭直到 EOF
      } else {
        out_open = false;
        close(out_pipe[0]);
        out_pipe[0] = -1;
      }
    }
    if (err_idx >= 0 && (fds[err_idx].revents & (POLLIN | POLLHUP | POLLERR))) {
      const ssize_t n = read(err_pipe[0], buf, sizeof(buf));
      if (n > 0) {
        if (err.size() < 2048) {
          err.append(buf, static_cast<size_t>(n));
        }
      } else {
        err_open = false;
        close(err_pipe[0]);
        err_pipe[0] = -1;
      }
    }
  }

  if (!reaped) {
    // 超时：强制结束并回收，避免僵尸
    kill(pid, SIGKILL);
    waitpid(pid, &status, 0);
    if (stderr_out) {
      *stderr_out = err;
    }
    return -2;
  }

  // 回收后再把剩余管道读干净（防止子进程已退出但数据还在管道里）
  if (out_open) {
    while (read(out_pipe[0], buf, sizeof(buf)) > 0) {}
    close(out_pipe[0]);
  }
  if (err_open) {
    ssize_t n = 0;
    while ((n = read(err_pipe[0], buf, sizeof(buf))) > 0) {
      if (err.size() < 2048) {
        err.append(buf, static_cast<size_t>(n));
      }
    }
    close(err_pipe[0]);
  }

  if (stderr_out) {
    *stderr_out = err;
  }
  if (WIFEXITED(status)) {
    return WEXITSTATUS(status);
  }
  return -1;
}

bool file_exists_nonempty(const std::string & path)
{
  struct stat st;
  if (stat(path.c_str(), &st) != 0) {
    return false;
  }
  return S_ISREG(st.st_mode) && st.st_size > 0;
}

void remove_if_exists(const std::string & path)
{
  std::remove(path.c_str());
}

// 标准 base64 解码。云端返回的音频字段是标准 base64（带 padding）。
std::string base64_decode(const std::string & in)
{
  static const std::string kChars =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::array<int, 256> table;
  table.fill(-1);
  for (size_t i = 0; i < kChars.size(); ++i) {
    table[static_cast<unsigned char>(kChars[i])] = static_cast<int>(i);
  }
  std::string out;
  out.reserve(in.size() * 3 / 4);
  int val = 0;
  int bits = -8;
  for (unsigned char c : in) {
    if (c == '=') {
      break;
    }
    const int d = table[c];
    if (d < 0) {
      continue;
    }
    val = (val << 6) + d;
    bits += 6;
    if (bits >= 0) {
      out.push_back(static_cast<char>((val >> bits) & 0xFF));
      bits -= 8;
    }
  }
  return out;
}
}  // namespace

AudioPlayer::AudioPlayer(rclcpp::Node * node, const CloudParams & params)
: node_(node), params_(params), logger_(node->get_logger())
{
  // 兜底语音路径：相对路径按包 share 解析
  std::string path = params_.offline_wav;
  if (!path.empty() && path[0] != '/') {
    try {
      path = ament_index_cpp::get_package_share_directory("cerberus_cloud") +
        "/" + path;
    } catch (const std::exception &) {
      // 包没装：保持相对路径，下面 exists 检查会失败并给出警告
    }
  }
  if (file_exists_nonempty(path)) {
    offline_path_ = path;
  } else {
    RCLCPP_WARN(
      logger_, "兜底语音不存在：%s（断网时只发文本）",
      params_.offline_wav.c_str());
  }

  // 延迟创建：voice 节点没起时也不能报错，service_is_ready 自己会返回 false
  if (!params_.release_mic_service.empty()) {
    release_client_ = node_->create_client<std_srvs::srv::SetBool>(
      params_.release_mic_service);
  }
}

std::string AudioPlayer::tts_edge(
  const std::string & text, const std::string & out_path)
{
  std::string err;
  // 2026-12-21：一次偶发失败（网络/微软服务）就会被 espeak 兜底成“机器人腔”，
  // 比没声音还难听。先重试一次（同一进程里第二次通常就好），仍失败交给上层。
  for (int attempt = 0; attempt < 2; ++attempt) {
    err.clear();
    const int rc = run_command(
      {"python3", "-m", "edge_tts", "--voice", params_.tts_voice,
        "--text", text, "--write-media", out_path},
      static_cast<int>(params_.tts_timeout) + 1, &err);
    if (rc == 127 || rc == -1) {
      RCLCPP_WARN(logger_, "edge-tts 未安装（pip3 install edge-tts）");
      return {};
    }
    if (rc == -2) {
      RCLCPP_WARN(logger_, "edge-tts 超时（%.1fs）", params_.tts_timeout);
      return {};
    }
    if (rc == 0 && file_exists_nonempty(out_path)) {
      return out_path;
    }
    std::string brief = err.substr(0, 200);
    RCLCPP_WARN(
      logger_, "edge-tts 失败(%d，第 %d 次)：%s", rc, attempt + 1,
      brief.c_str());
  }
  return {};
}

std::string AudioPlayer::tts_espeak(const std::string & text)
{
  const std::string out = "/tmp/web_say_espeak.wav";
  for (const auto & exe : {"espeak-ng", "espeak"}) {
    const int rc = run_command(
      {exe, "-v", "zh", "-s", "160", text, "-w", out}, 12);
    if (rc == 0 && file_exists_nonempty(out)) {
      return out;
    }
  }
  RCLCPP_WARN(logger_, "espeak-ng 未安装，离线播报不可用");
  return {};
}

std::string AudioPlayer::tts_wav(const std::string & text)
{
  const std::string mp3 = "/tmp/web_say.mp3";
  const std::string wav = "/tmp/web_say_16k.wav";
  remove_if_exists(mp3);
  remove_if_exists(wav);

  std::vector<std::string> errors;
  std::string src;

  const std::string & engine = params_.tts_engine;
  const bool want_edge =
    (engine == "edge-tts" || engine == "edge" || engine == "auto");
  // 只有显式选了 espeak / auto 才允许掉进 espeak-ng。
  // 默认的 edge-tts 失败就宁可不播（文字照发），也不要用那种难听的机械音兜底。
  const bool want_espeak =
    (engine == "espeak" || engine == "espeak-ng" || engine == "auto");

  if (want_edge) {
    src = tts_edge(text, mp3);
    if (src.empty()) {
      errors.push_back("edge-tts");
    }
  }
  if (src.empty() && want_espeak) {
    src = tts_espeak(text);
    if (src.empty()) {
      errors.push_back("espeak-ng");
    }
  }
  if (src.empty()) {
    std::string joined;
    for (const auto & e : errors) {
      if (!joined.empty()) {
        joined += "/";
      }
      joined += e;
    }
    RCLCPP_WARN(
      logger_, "TTS 合成失败（%s）：%s",
      joined.empty() ? "未配置引擎" : joined.c_str(),
      text.substr(0, 40).c_str());
    return {};
  }

  // 统一转 16k/mono——voicehat 只吃这个格式，且 aplay 直连 plughw
  // 时由 plug 层做转换会产生额外延迟，不如自己先转好。
  std::vector<std::string> ff = {"ffmpeg", "-y", "-loglevel", "error", "-i", src};
  // 先用 loudnorm 把不同 TTS 音色/云端音频拉到统一响度，再叠 volume 微调，
  // 最后 alimiter 防削顶。某些精简版 ffmpeg 没有 loudnorm/alimiter 时，
  // 上面的 run_command 可能失败；调用方会回退原文件，下面再提供一条只用
  // volume 的保守链。
  if (params_.tts_loudnorm) {
    char filt[256];
    std::snprintf(
      filt, sizeof(filt),
      "loudnorm=I=%.1f:TP=%.1f:LRA=7,volume=%.1fdB,alimiter=limit=0.89:attack=5:release=50,aresample=16000",
      params_.tts_target_lufs, params_.tts_peak_db, params_.say_gain_db);
    ff.push_back("-af");
    ff.push_back(filt);
  } else if (params_.say_gain_db != 0.0) {
    char filt[96];
    std::snprintf(
      filt, sizeof(filt), "volume=%.1fdB,aresample=16000",
      params_.say_gain_db);
    ff.push_back("-af");
    ff.push_back(filt);
  } else {
    ff.push_back("-af");
    ff.push_back("aresample=16000");
  }
  ff.push_back("-ac");
  ff.push_back("1");
  ff.push_back(wav);

  int rc = run_command(ff, 20);
  if (rc != 0 && params_.tts_loudnorm) {
    RCLCPP_WARN(
      logger_, "ffmpeg loudnorm 链失败(%d)，回退 volume/aresample", rc);
    ff = {"ffmpeg", "-y", "-loglevel", "error", "-i", src};
    char filt[96];
    std::snprintf(filt, sizeof(filt), "volume=%.1fdB,alimiter=limit=0.89,aresample=16000",
      params_.say_gain_db);
    ff.push_back("-af");
    ff.push_back(filt);
    rc = run_command(ff, 20);
  }
  if (rc != 0) {
    RCLCPP_WARN(logger_, "ffmpeg 归一化失败(%d)，直接播原文件", rc);
    return src;
  }
  return wav;
}

bool AudioPlayer::play_wav(const std::string & path)
{
  if (path.empty()) {
    return false;
  }
  const int rc = run_command({"aplay", "-D", params_.playback_device, path}, 60);
  if (rc == 127 || rc == -1) {
    RCLCPP_WARN(logger_, "aplay 未安装，无法播报");
    return false;
  }
  if (rc == -2) {
    RCLCPP_WARN(logger_, "aplay 播放超时（60s）");
    return false;
  }
  if (rc != 0) {
    RCLCPP_WARN(
      logger_, "aplay 播放失败(%d) device=%s", rc,
      params_.playback_device.c_str());
    return false;
  }
  return true;
}

bool AudioPlayer::play_any(const std::string & path, bool is_wav)
{
  if (path.empty()) {
    return false;
  }
  std::string play_path = path;
  if (!is_wav) {
    // 直接 aplay 只吃 wav；mp3 先 ffmpeg 转 16k 单声道
    const std::string conv = "/tmp/cloud_reply_16k.wav";
    remove_if_exists(conv);
    char filt[96];
    std::snprintf(filt, sizeof(filt),
      "volume=%.1fdB,alimiter=limit=0.89", params_.say_gain_db);
    const int rc = run_command(
      {"ffmpeg", "-y", "-loglevel", "error", "-i", path,
        "-af", filt, "-ar", "16000", "-ac", "1", conv}, 15);
    if (rc == 127 || rc == -1) {
      RCLCPP_WARN(logger_, "ffmpeg 未安装，云端 mp3 无法播放");
      return false;
    }
    if (rc == -2) {
      RCLCPP_WARN(logger_, "ffmpeg 转码超时（音频过大？）");
      return false;
    }
    if (rc != 0) {
      RCLCPP_WARN(logger_, "ffmpeg 转码失败(%d)", rc);
      return false;
    }
    play_path = conv;
  }
  return play_wav(play_path);
}

bool AudioPlayer::play_base64(const std::string & b64, const std::string & fmt)
{
  const bool is_wav = (fmt != "mp3");
  const std::string tmp = is_wav ? "/tmp/cloud_reply.wav" : "/tmp/cloud_reply.mp3";
  const std::string raw = base64_decode(b64);
  if (raw.empty()) {
    RCLCPP_WARN(logger_, "云端音频 base64 解码失败（空内容）");
    return false;
  }
  std::ofstream f(tmp, std::ios::binary);
  if (!f) {
    RCLCPP_WARN(logger_, "写入临时音频失败：%s", tmp.c_str());
    return false;
  }
  f.write(raw.data(), static_cast<std::streamsize>(raw.size()));
  f.close();
  // 与 play_payload/say 一致：播放期间先借走麦克风（半双工），并拿播放锁。
  // 之前漏了这两步：云端 audio 播放时 voice 仍开麦 → 录到 TTS（如“我叫小克…”）
  // 又命中唤醒词“小克”自唤醒；同时也可能与 say()/网页播报并发抢 aplay。
  std::lock_guard<std::mutex> lock(play_mutex_);
  acquire_mic();
  bool played = false;
  try {
    played = play_any(tmp, is_wav);
  } catch (...) {
    release_mic();
    throw;
  }
  release_mic();
  return played;
}

bool AudioPlayer::play_offline()
{
  // 用构造时解析出的绝对路径，不是 params_.offline_wav：后者是
  // "media/offline.wav" 这样的相对路径，从 systemd/launch 启动时
  // 工作目录不是包目录，直接 aplay 会找不到文件。
  if (offline_path_.empty()) {
    return false;
  }
  std::lock_guard<std::mutex> lock(play_mutex_);
  acquire_mic();
  bool played = false;
  try {
    played = play_wav(offline_path_);
  } catch (...) {
    release_mic();
    throw;
  }
  release_mic();
  return played;
}

bool AudioPlayer::call_release(bool hold)
{
  if (!release_client_ || !release_client_->service_is_ready()) {
    return true;
  }
  auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
  req->data = hold;
  auto future = release_client_->async_send_request(req);
  // 这是 worker 线程里的同步等待，不是在 executor 回调里，安全。
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::seconds(8);
  while (std::chrono::steady_clock::now() < deadline) {
    if (future.wait_for(std::chrono::milliseconds(20)) ==
      std::future_status::ready)
    {
      const auto resp = future.get();
      if (!resp->success) {
        RCLCPP_WARN(logger_, "麦克风操作被拒：%s", resp->message.c_str());
      }
      return resp->success;
    }
  }
  RCLCPP_WARN(logger_, "麦克风服务无响应（8s）");
  return true;
}

bool AudioPlayer::acquire_mic()
{
  return call_release(true);
}

void AudioPlayer::release_mic()
{
  call_release(false);
}

bool AudioPlayer::say(const std::string & text)
{
  std::lock_guard<std::mutex> lock(play_mutex_);
  const std::string wav = tts_wav(text);
  if (wav.empty()) {
    return false;
  }
  acquire_mic();
  bool played = false;
  try {
    played = play_wav(wav);
  } catch (...) {
    release_mic();
    throw;
  }
  release_mic();
  return played;
}

bool AudioPlayer::play_payload(const std::string & path, bool is_wav)
{
  std::lock_guard<std::mutex> lock(play_mutex_);
  acquire_mic();
  bool played = false;
  try {
    played = play_any(path, is_wav);
  } catch (...) {
    release_mic();
    throw;
  }
  release_mic();
  return played;
}

}  // namespace cerberus_cloud_cpp
