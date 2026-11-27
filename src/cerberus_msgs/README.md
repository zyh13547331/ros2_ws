# cerberus_msgs

全工程共享的 ROS 接口定义（.msg / .srv）。纯接口包，无节点。
**改这里的任何定义都要全量重编**：它是所有 cerberus_* 包的依赖根，
colcon 会连锁重建下游（板子上全量约 20+ 分钟）。

## 消息

| 消息 | 用途 | 生产者 → 消费者 |
|---|---|---|
| `Detection.msg` | 单个检测：类别、置信度、框（tlwh）、3D 中心（可用时） | `vision_node` → `byte_tracker` / `follow_person` / `semantic_projection` |
| `DetectionArray.msg` | 一帧的全部检测 | 同上，数组版 |
| `TaskCommand.msg` | 任务命令（历史接口，现主要走 MQTT→remote_bridge） | — |
| `TaskStatus.msg` | 任务状态：模式、目标、阶段、速度 | `follow_person` / `mode_manager` → `monitor_node`（转 MQTT） |

## 服务

| 服务 | 用途 | 服务端 |
|---|---|---|
| `SetMode.srv` | 切换任务模式（idle/follow/waypoint/teleop/estop），带 `vision_enabled` 与 `enable_classes` 字段 | `mode_manager` |
| `SetVision.srv` | 运行中开关视觉推理 / 调白名单，不用重启节点 | `vision_node` |
| `VerifyCode.srv` | 云端验证码校验（cloud 链路） | `cloud_gateway_node` |

## 约定

- 字段只增不改序：消息布局是 ABI，加字段放尾部；改类型/顺序必须全量重编并
  同步所有读写方。
- `Detection` 的框用 `tlwh`（top-left-width-height），与 COCO/YOLO 习惯一致，
  不是 min/max。
- 话题上的 `header.frame_id`：检测框相关一律相机系或像素（无 frame 语义），
  3D 字段用 `camera_link`；进 Nav2 的障碍在 `odom`/`map`。
