# cerberus_voice_cpp

`voice_control_node` 在 RDK X5 上离线运行 SenseVoice 识别与 Silero VAD，将识别
结果转换为任务模式或地图点位导航命令。麦克风采集使用 ALSA；语音识别不依赖
云端 ASR。云端咨询由 `cerberus_cloud_cpp` 单独处理。

## 启动

```bash
ros2 launch cerberus_voice_cpp voice.launch.py
```

默认唤醒词为「小克」，可通过 launch 参数覆盖；参数文件中的别名仍然生效：

```bash
ros2 launch cerberus_voice_cpp voice.launch.py wake_word:=乐哥
```

`system.launch.py` 会把语音与云端网关包含在整机启动中。`voice.launch.py` 默认
读取包内 `config/voice_params.yaml`；模型目录、ALSA 设备等参数请在该文件中配置。

离线自检使用 16 kHz、单声道、16-bit PCM WAV，走与实时音频相同的 VAD、识别和
意图处理链路；测试语音如果命中命令，仍会执行对应动作：

```bash
ros2 launch cerberus_voice_cpp voice.launch.py \
  test_wav:=/path/to/test_16k_mono.wav
```

## 音频与识别流程

```text
ALSA 麦克风
  -> 原生格式/采样率采集
  -> 转单声道（默认多声道取平均）
  -> 降采样时抗混叠低通
  -> 线性插值重采样并转换为 16 kHz / mono / S16
  -> Silero VAD 切句
  -> SenseVoice 解码
  -> 唤醒窗口、意图/点位匹配
```

采集端按顺序尝试 `S32_LE/2ch`、`S32_LE/1ch`、`S16_LE/2ch`、
`S16_LE/1ch`，采样率协商为设备可提供的接近值，再由节点统一转换为识别器需要
的 16 kHz 单声道 S16。降采样时先低通滤波以降低混叠；输出在转换为 S16 时限幅。
`mic_channel: -1` 表示多声道取平均，`0` / `1` 可用于诊断时指定声道。

默认使用 `hw:0,0` 直接读取设备，避免 ALSA 插件在 32 位到 16 位转换时丢掉
有效高位。播放使用独立的 `plughw:0,0` 句柄。由于 voicehat codec 的录放时钟
限制，默认半双工：播放提示音前暂停并关闭采集流，播放结束后等待
`half_duplex_reopen_ms` 再恢复录音。云端 TTS 通过借麦服务等待采集真正关闭后播放。

## 唤醒、命令与安全边界

- 默认唤醒词为「小克」；`wake_aliases` 中的分号分隔别名也会触发唤醒。
  唤醒后播放 `media/xiaoke_16k.wav`，进入会话窗口（默认 `session_window=30s`）。
- 会话窗口内可说跟随/停止/急停/接管/取消导航等命令和点位导航；执行一条本地
  命令后不立即关窗，可以继续说下一句。连续 `session_max_misses`（默认 2）次
  没听懂则主动结束会话；无语音超过 `session_window` 秒也自动结束。
- 未匹配的文本会作为咨询交给云端网关；云端思考和播报期间节点分别发布
  `/cerberus/voice/status` 的 `thinking` / `speaking` 状态，回复后恢复 `awake`。
- `command_map` 的安全词表优先：`急停`、`停止跟随/取消导航` 等本地精确命中，
  不依赖云端。
- `poi_prefixes` 支持「去柜台」「导航到前台」等说法；点位名称/别名由
  `cerberus_mapping/maps/pois.json` 管理。匹配后通过 `/cerberus/local_command`
  发 `nav.goto_poi`，由 `remote_bridge` 复用远程导航的急停锁存、仲裁和回执路径。
- 语音节点只切换模式或请求点位导航，不发布遥控速度，也不能解除急停。
- 关闭唤醒需要同时将 `wake_word` 与 `wake_aliases` 设为空；此时听到配置的指令
  即执行。仅清空主唤醒词而保留别名仍然启用唤醒门控。

## 参数

下表为当前 `config/voice_params.yaml` 默认值；路径可按设备实际安装位置覆盖。

| 参数 | 默认值 | 说明 |
|---|---|---|
| `model_dir` | `/root/models/models/xiaowangge--sherpa-onnx-sense-voice-small/snapshots/master` | SenseVoice 模型目录 |
| `model_path` / `tokens_path` | `model_dir/model_q8.onnx` / `model_dir/tokens.txt` | ASR 模型与词表 |
| `vad_model` | `model_dir/silero-vad/model.onnx` | Silero VAD 模型 |
| `alsa_device` | `hw:0,0` | ALSA 采集设备 |
| `mic_channel` | `-1` | `-1` 取平均；非负值指定声道 |
| `playback_device` | `plughw:0,0` | 唤醒提示音播放设备 |
| `gain` | `1.6` | 软件采集基础增益 |
| `capture_agc_enabled` | `true` | 采集 AGC（弱语音自动抬升，安静时不放大） |
| `capture_agc_target_rms` | `0.06` | AGC 目标 RMS |
| `capture_agc_max_gain` / `min_gain` | `3.0` / `0.8` | AGC 增益上下限 |
| `reply_gain_db` | `3.0` | 唤醒应答提示音增益（dB） |
| `half_duplex` | `true` | 播音时暂停采集 |
| `half_duplex_reopen_ms` | `30` | 播放后恢复采集前的等待时间 |
| `release_service` | `/cerberus/voice/release_mic` | 云端播报时的 `SetBool` 借麦服务 |
| `wake_word` | `小克` | 主唤醒词；可由 launch 参数覆盖 |
| `wake_aliases` | 见 YAML | 分号分隔的唤醒词听写别名 |
| `wake_window` | `6.0` | 兼容旧配置的窗口值（session_window<=0 时使用） |
| `session_window` | `30.0` | 会话窗口，一次唤醒可连续对话的秒数 |
| `session_max_misses` | `2` | 连续未识别多少次后结束会话 |
| `reply_wav` | `media/xiaoke_16k.wav` | 唤醒应答 WAV，相对路径按包 share 目录解析 |
| `num_threads` | `1` | SenseVoice 解码线程数 |
| `vad_threshold` | `0.40` | VAD 阈值 |
| `min_silence_duration` | `0.35` | 句尾静音时长，秒 |
| `max_speech_duration` | `8.0` | 单句最长时长，秒 |
| `command_map` | 见 YAML | 关键词到模式的映射 |
| `poi_prefixes` | `导航到;导航去;带我去;去;到` | 点位导航触发前缀 |
| `test_wav` | 空 | 设置后使用 WAV 自检，代替实时麦克风 |

`voice.launch.py` 的 `wake_word` 默认值与 YAML 保持一致；若修改默认唤醒词，请
同步更新 launch 参数默认值，避免 launch 覆盖 YAML。

## ROS 接口

| 名称 | 用途 |
|---|---|
| `/cerberus/voice/text` (`std_msgs/msg/String`) | 每句非空识别文本 |
| `/cerberus/voice/intent` (`std_msgs/msg/String`) | 命中模式命令时发布 `{text, mode}` |
| `/cerberus/voice/status` (`std_msgs/msg/String`) | 唤醒状态事件：`awake`、`consult`、`cmd`、`thinking`、`speaking`、`idle` |
| `/cerberus/voice/level` (`std_msgs/msg/String`) | 约 5 Hz 电平 JSON：RMS、peak、dBFS、增益、VAD 阈值、设备和声道 |
| `/cerberus/mode/set_mode` (`cerberus_msgs/srv/SetMode`) | 请求任务层切换模式 |
| `/cerberus/voice/release_mic` (`std_srvs/srv/SetBool`) | 半双工模式下借出/归还麦克风 |
| `/cerberus/local_command` (`std_msgs/msg/String`) | 点位导航命令，供 `remote_bridge` 消费 |

`/cerberus/voice/status` 是供云端网关和网页消费的状态机事件，不要把实时电平帧
混入该话题；音频诊断数据单独发布到 `/cerberus/voice/level`。

## 依赖与排查

构建依赖 ALSA 开发库、ROS 2 Humble 和 sherpa-onnx C API。CMake 默认从
`/root/.local/lib/python3.10/site-packages/sherpa_onnx` 查找头文件与共享库；交叉
编译或非默认安装位置可通过 `-DSHERPA_ROOT=/path/to/sherpa_onnx` 指定。目标板还
须安装 `libasound2`、SenseVoice 与 Silero VAD 模型文件。

设备打不开时先用 `arecord -l` 核对采集卡号，并检查 `alsa_device`。排查无声或
唤醒失败时查看 `/cerberus/voice/level`：说话时 RMS 仍很低通常是设备/接线问题；
电平正常但没有转写，再检查 VAD 参数、模型路径和节点日志。

源码按职责拆分：`audio_capture` 负责 ALSA 采集、格式转换与播放；`asr_engine`
封装 sherpa-onnx C API；`command_map` 负责文本匹配；`wav_reader` 读取提示音和自检
WAV；`voice_control_node` 编排线程、唤醒状态和 ROS 接口。
