# cerberus_cloud_cpp

云端导购网关：把「云端返回的播报文本」变成车上喇叭的声音，并把车端的唤醒/
识别结果回给云端。原 Python 实现（`cerberus_cloud/cloud_gateway_node.py`）已
移植为 C++，A/B 台架 10 项（窗口开合 / 兜底 / 网页播报）逐项一致。

## 可执行

| 可执行 | 节点名 | 用途 |
|---|---|---|
| `cloud_gateway_node` | `cloud_gateway` | 订云端回复、调云端咨询、放 TTS/兜底音频 |

## 数据流

```
语音节点唤醒 -> /cerberus/voice/status (awake)
                        |
                        v
本节点 --HTTP POST--> 云端 /consult  --HTTP 回复--> 播报文本
                        |
                        v
        /cerberus/voice/say  --> 音频播放（TTS 或兜底 wav）
```

- 唤醒窗口内把识别文本发去云端 `url`（`/consult`），拿到回复文本后播报。
- 云端不可达 / 超时（`timeout_s`）/ `enabled:=false` → 播 `offline_wav`
  兜底音频（默认 `media/offline.wav`，已随包装到
  `share/cerberus_cloud_cpp/media/`）。
- TTS 引擎默认 `edge-tts`（联网合成），可换本地引擎；合成后走 `aplay` 播放，
  播放设备由 `playback_device` 指定（默认 ALSA 设备）。
- **借麦**：半双工配置下，播报期间通过 `/cerberus/voice/release_mic`
  (`std_srvs/srv/SetBool`) 请求语音节点关闭采集流，服务在录音真正停止后才返回；
  播放完成后归还麦克风。语音包默认启用半双工，设备与借麦参数见
  [`cerberus_voice_cpp` 文档](../cerberus_voice_cpp/README.md)。若关闭半双工，语音节点
  不会创建该服务，云端播报不能再依赖借麦来避免录放冲突。

## 关键参数（`cloud_params.cpp`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `url` | 云端地址 | `/consult` 接口；置 127.0.0.1:9 之类可强制走兜底测试 |
| `timeout_s` | 6.0 | 单次 HTTP 超时 |
| `robot_id` | cerberus_01 | 上报给云端的设备标识 |
| `session_ttl` | 120.0 | 会话保持秒数 |
| `enabled` | true | false = 完全不联网，直接兜底 |
| `tts_engine` | edge-tts | 合成引擎 |
| `tts_timeout` | 15.0 | TTS 合成超时 |
| `say_gain_db` | 0.0 | 播报音量增益 |
| `playback_device` | ALSA 设备 | aplay -D 参数 |
| `offline_wav` | media/offline.wav | 兜底音频（相对路径按 share 目录解析） |
| `say_topic` | /cerberus/voice/say | 播报文本出口 |

## 实现要点（移植踩过的坑）

- **收 HTTP 响应**：最初用 `popen(cmd,"w")` 读不到 stdout。改为「请求体先落盘
  → `popen(cmd,"r")` 收响应」。
- **兜底音频路径**：`fallback()` 传相对路径 `media/offline.wav` 找不到文件。
  改用已解析的绝对路径 `offline_path_`，并新增 `play_offline()`。
- 依赖头文件 `httplib.h`、`nlohmann/json.hpp` 在系统 `/usr/include` 可用。

## 按职责拆分的源文件

```
include/cerberus_cloud_cpp/  cloud_params.hpp  audio_player.hpp  cloud_gateway_node.hpp
src/                         cloud_params.cpp   audio_player.cpp   cloud_gateway_node.cpp   main.cpp
```

`audio_player` 单独成文件：TTS 合成、ffmpeg 转码、aplay 播放、借麦信号都收在
这里，节点本体只管「云端 ↔ 话题」的编排。
