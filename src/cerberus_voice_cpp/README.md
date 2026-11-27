# cerberus_voice_cpp

离线语音节点 `voice_control_node`：唤醒词 + 命令词识别，全在板端跑，
不依赖云端 ASR。识别到的意图转成任务模式切换 / 播报请求。

## 可执行 / 启动

```bash
ros2 launch cerberus_voice_cpp voice.launch.py
ros2 run cerberus_voice_cpp voice_control_node
```

## 数据流

```
麦克风(ALSA) -> VAD 切句 -> sherpa-onnx 识别 -> 唤醒词判定 -> 命令词匹配
                                                        |
                          /cerberus/voice/text (识别文本，给云端/网页)
                          /cerberus/voice/intent (意图，如 follow/stop/estop)
                          /cerberus/mode/set_mode (直接切模式服务)
                          /cerberus/voice/status (awake 窗口开合)
                          /cerberus/voice/release_mic (云端借麦)
```

- 喊「乐乐」唤醒 → 播「在的」→ **6 秒窗口**内说指令才执行（跟随/停止/急停/
  接管/导航）；窗口外的话只记录不动作。
- 唤醒期间通过 `release_mic` 让云端网关让出麦克风，避免互相抢设备。

## 关键参数（`voice_params.yaml`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `wake_word` | 乐乐 | 唤醒词（支持别名，`;` 分隔） |
| `model_path` | .../model_q8.onnx | 识别模型（sherpa-onnx，量化版） |
| `tokens_path` | .../tokens.txt | 模型词表 |
| `vad_model` | .../silero-vad/model.onnx | VAD 切句模型 |
| `alsa_device` | plughw:0,0 | 麦克风 ALSA 设备 |
| `num_threads` | 1 | 识别线程（板子 8 核但全栈满载，默认压到 1） |
| `vad_threshold` | 0.5 | VAD 灵敏度 |
| `min_silence_duration` | 0.5 | 断句静音阈值 s |
| `max_speech_duration` | 8.0 | 单句最长 s |
| `gain` | 1.0 | 采集增益 |
| `text_topic` | /cerberus/voice/text | 识别文本出口 |
| `mode_service` | /cerberus/mode/set_mode | 切模式 |
| `release_service` | /cerberus/voice/release_mic | 借麦信号 |

## 实现要点（移植踩过的坑）

- sherpa-onnx 走**纯 C API**（`c-api`），不链 cxx-api：cxx wrapper 的
  std::string config 在本机 Create 时崩，C 层 POD struct 稳定。
- 模型路径硬编码在 `/root/.local/lib/python3.10/site-packages/sherpa_onnx/`
  下（`CMakeLists.txt` 的 `SHERPA_ROOT`），RPATH 指到这里。重装 Python 环境
  后路径变了要同步改。
- ALSA 采集直接读麦克风，不走 usb_camera 那套。
- 应答音频（唤醒播「在的」）按 `share/cerberus_voice_cpp/media/` 解析相对
  路径，随包安装。

## 源文件

`voice_control_node`（编排）、`asr_engine`（sherpa 封装）、`audio_capture`
（ALSA）、`command_map`（唤醒词/命令词匹配）、`wav_reader`（应答音）。
