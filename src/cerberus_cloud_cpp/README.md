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

- 唤醒窗口内把识别文本发去云端：优先 `POST {url}/chat`（带 context、返回
  reply/speak/actions），/chat 不存在（404/405/501）时回退老的 `/ask`。
  收到回复后播报；若带 `actions`，经本地策略层校验后发 `/cerberus/local_command`。
- 本地策略层拒绝白名单外命令、不存在的 POI/越界坐标；急停锁存时只放行
  `nav.cancel`/`mode.set(idle)`/`voice.say`；长距离导航默认需要用户说“确认”
  后才执行（20s 内有效，说“取消”丢弃）。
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
| `cloud_url` | 云端地址 | `{url}/chat`（失败回退 `/ask`）；置 127.0.0.1:9 可强制走兜底测试 |
| `chat_path` / `ask_path` | `/chat` / `/ask` | 工具调用 / 老纯问答路径 |
| `chat_enabled` | true | false = 只走老 `/ask` |
| `maps_dir` | `~/ros2_ws/src/cerberus_mapping/maps` | POI 与地图边界校验来源 |
| `confirm_required` | true | 长距离导航是否二次确认 |
| `confirm_distance_m` | 3.0 | 超过该距离需要确认 |
| `confirm_timeout_s` | 20.0 | 确认等待超时 |
| `local_cmd_topic` | `/cerberus/local_command` | 动作下发到 remote_bridge 的本地入口 |
| `mode_topic` / `odom_topic` / `battery_topic` / `diagnostics_topic` | 见默认 | 组装 /chat context 的上下文来源 |
| `timeout_s` | 6.0 | 单次 HTTP 超时 |
| `robot_id` | cerberus_01 | 上报给云端的设备标识 |
| `session_ttl` | 120.0 | 会话保持秒数 |
| `enabled` | true | false = 完全不联网，直接兜底 |
| `tts_engine` | edge-tts | 合成引擎 |
| `tts_timeout` | 15.0 | TTS 合成超时 |
| `say_gain_db` | 3.0 | 播报音量微调（dB） |
| `tts_loudnorm` | true | TTS 做 EBU 响度归一化 + 峰值限幅 |
| `tts_target_lufs` | -16.0 | 归一化目标响度（LUFS） |
| `tts_peak_db` | -1.5 | 峰值上限（dBFS） |
| `playback_device` | ALSA 设备 | aplay -D 参数 |
| `offline_wav` | media/offline.wav | 兜底音频（相对路径按 share 目录解析） |
| `say_topic` | /cerberus/voice/say | 播报文本出口 |

## 实现要点（移植踩过的坑）

- **收 HTTP 响应**：最初用 `popen(cmd,"w")` 读不到 stdout。改为「请求体先落盘
  → `popen(cmd,"r")` 收响应」。
- **兜底音频路径**：`fallback()` 传相对路径 `media/offline.wav` 找不到文件。
  改用已解析的绝对路径 `offline_path_`，并新增 `play_offline()`。
- 依赖头文件 `httplib.h`、`nlohmann/json.hpp` 在系统 `/usr/include` 可用。

## /chat 协议

请求：

```json
{"robot_id":"cerberus_01","session":"a1b2c3",
 "text":"带我去饮料区",
 "context":{"mode":"idle","estop":false,
            "pose":{"x":1.2,"y":-0.4},
            "pois":["收银台","充电桩"],
            "battery":86.0,"last_poi":"收银台"}}
```

响应：

```json
{"reply":"好，去饮料区。","speak":"好，带你去饮料区。",
 "actions":[{"command_type":"nav.goto_poi","args":{"name":"饮料区"},"priority":2}],
 "end_session":false}
```

`actions` 支持 `nav.goto_poi`、`nav.goto_indoor`、`nav.cancel`、
`follow.start`/`follow.stop`、`mode.set`（仅 idle/follow/waypoint）、
`mode.get`、`telemetry.get`、`voice.say`。模型永远不直接控制机器人。

## 按职责拆分的源文件

```
include/cerberus_cloud_cpp/  cloud_params.hpp  audio_player.hpp  cloud_gateway_node.hpp
src/                         cloud_params.cpp   audio_player.cpp   cloud_gateway_node.cpp   main.cpp
```

`audio_player` 单独成文件：TTS 合成、ffmpeg 转码、aplay 播放、借麦信号都收在
这里，节点本体只管「云端 ↔ 话题」的编排。

## 动作回执（2026-12-21 晚新增）

`remote_bridge` 的 `ack()` / `event()` 除了发 MQTT，现在还会在各同一份 JSON 发到
ROS 话题 **`/cerberus/remote/feedback`**（`std_msgs/String`）：

- `{"type":"ack", "msg_id":..., "ok":..., "code":..., "message":..., "task_id":..., "ts":...}`
- `{"type":"event", "kind":"goal_started|goal_finished|goal_rejected", "task_id":..., "status":..., "message":...}`

`cloud_gateway_node` 订阅它，用 `execute_action()` 时记下的 `msg_id` / `task_id` 对回执：

| 回执 | 行为 |
|---|---|
| ack `ok=false` | 播报「刚才的操作没成功：<车端 message>」，记 last_action |
| ack `ok=true` | 记 `ACCEPTED`，继续等导航结果 |
| goal_finished `SUCCEEDED` | 播报「到啦，这里就是<点位>。」 |
| goal_finished `ABORTED` | 播报「抱歉，导航没能到达，中途停下了。」 |
| goal_finished `CANCELED` | 不额外播报（用户/其它来源取消） |
| goal_rejected | 播报「导航没能开始，被拒绝了。」 |

回执结果还会写进下一次 `/chat` 请求的 `context.last_action`
（`command_type / poi / status / ok / message / age_s`）——云端因此能回答
“到了吗 / 刚才成功了吗 / 怎么停了”。

实现注意：

- `execute_action()` 的 `msg_id` 现在是 `voice-cloud-<毫秒时间戳>-<seq>`（`task_id` 同源），
  因为 `remote_bridge` 的幂等 `seen_` 缓存跨 gateway 进程仍在：重启网关后如果又从
  `voice-cloud-1` 开始，会被当“重复命令”静默忽略（连 ack 都没有）。
- 一个回合多个 action 的 task_id 以前共用同一时间戳，会串台；现在每个 action 唯一。
- 只有 `cloud_gateway` 自己发的动作才匹配（非本节点来源的 ack 会被忽略）；
  动作 `ACCEPTED` 后，非导航类动作立即从 pending 表清掉，避免越跑越大。
- `goal_finished` / `goal_rejected` 事件补了 `task_id` 字段（`goal_started` 原来就有）。
