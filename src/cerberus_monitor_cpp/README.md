# cerberus_monitor

Cerberus 小车的**远程监控桥**：把 ROS 侧遥测上行到 MQTT，把云端命令下行回 ROS。
不含业务逻辑，只做搬运与字段映射；broker 不可达时节点照常运行并自动重连。

## 数据流

| 方向 | ROS 话题 | MQTT 主题 | 说明 |
|---|---|---|---|
| 上行 | `/cerberus/task/status`（`cerberus_msgs/TaskStatus`） | `cerberus/<device_id>/task_status` | 任务状态变化时即发 |
| 上行 | `odom`（`nav_msgs/Odometry`） | `cerberus/<device_id>/position` | 按 `position_interval` 周期采样最近一帧 |
| 下行 | `task_command`（`cerberus_msgs/TaskCommand`） | `cerberus/<device_id>/command` | 收到 JSON 报文即发布 |

上行报文均为 JSON（UTF-8，非 ASCII 不转义）。

`TaskCommand` 下行是历史兼容接口：当前 `mode_manager` 只接收并记录该消息，
不会执行命令。实际远程任务请启用 `with_bridge:=true`，使用下方
`remote_bridge` 的命令信封与业务接口。

## 运行

```bash
ros2 launch cerberus_monitor_cpp monitor.launch.py
ros2 launch cerberus_monitor_cpp monitor.launch.py broker_host:=192.168.1.10 device_id:=cerberus_02
```

## 参数

默认值全部来自 `config/monitor_params.yaml`（改 yaml 即生效，`--symlink-install`
下无需重编译），同名 launch 参数可逐项覆盖：

| 参数 | 默认 | 说明 |
|---|---|---|
| `broker_host` | `100.103.205.8` | MQTT broker 地址 |
| `broker_port` | `1883` | broker 端口 |
| `keepalive` | `60` | MQTT 心跳 s |
| `qos` | `1` | 发布/订阅 QoS |
| `username` / `password` | 空 | broker 认证，空 = 匿名 |
| `device_id` | `cerberus_01` | 设备标识，决定主题前缀 |
| `mqtt_client_id` | 空 | MQTT client id，空则用 `device_id`；同 broker 多机必须唯一 |
| `mqtt_topic_prefix` | `cerberus` | 主题前缀 |
| `position_interval` | `2.0` | 位姿上报周期 s，<=0 关闭 |
| `task_status_topic` | `/cerberus/task/status` | 订阅：任务状态 |
| `odom_topic` | `odom` | 订阅：里程计 |
| `task_command_topic` | `task_command` | 发布：任务命令 |

## 断网行为

节点不因 broker 不可达而退出：MQTT 采用非阻塞连接 + 1~30s 指数退避自动重连，
重连后自动恢复订阅。断线期间上行按 QoS 语义处理（QoS 0 丢弃、QoS>0 缓存待重连发送）。

## remote_bridge（业务逻辑，独立节点）

`monitor_node` 只搬数据；**所有业务判断在 `remote_bridge`**：解析命令、去重、
仲裁优先级，再调用 `mode_manager` / Nav2 / `chassis_driver` 的真实接口。
两者进程分离、MQTT client_id 不同（bridge 自动加 `-bridge` 后缀，避免互踢）。

```bash
ros2 launch cerberus_monitor_cpp monitor.launch.py with_bridge:=true
```

### 下行命令

同一主题 `<prefix>/<device_id>/command`，统一信封：

```json
{"msg_id":"uuid","ts":1762400000.1,"ttl_ms":3000,"priority":2,
 "command_type":"nav.goto_indoor","task_id":"t-001",
 "payload":{"x":1.2,"y":0.3,"yaw_deg":90}}
```

| command_type | payload | 说明 |
|---|---|---|
| `mode.set` | `{mode}` | `idle/follow/waypoint/estop` |
| `mode.get` | `{}` | 查询模式 |
| `follow.start` / `follow.stop` | `{}` | 等价于切 `follow` / `idle` |
| `nav.goto_indoor` | `{x,y,yaw\|yaw_deg,frame_id}` | 单点导航 |
| `nav.waypoints` | `{points:[{x,y,yaw}],loops}` | 多点导航，`stop_on_failure=true` |
| `nav.goto_outdoor` | `{lat,lon}` | **始终返回 UNSUPPORTED**（无 GPS 融合） |
| `nav.cancel` / `task.cancel` | `{}` | 取消当前目标 |
| `task.pause` / `task.resume` | `{}` | 暂停 = 取消；恢复 = 重发上次目标 |
| `task.status` | `{}` | 返回模式/急停/接管等状态 |
| `teleop.enable` | `{max_v,max_w}` | 进入人工接管（只能收紧上限） |
| `teleop.cmd` | `{vx,wz}` | 10~20Hz；默认不回 ack |
| `teleop.disable` | `{}` | 退出接管并切 `idle` |
| `safety.estop` / `safety.clear_estop` / `safety.clear_fault` | `{}` | 底盘锁存急停 |
| `localization.relocalize` | `{x,y,yaw}` | 发布 `/initialpose` |
| `config.set` | `{teleop_max_v,teleop_max_w}` | 仅本节点可热改项 |
| `media.start` / `media.stop` / `media.snapshot` | — | **UNSUPPORTED**，视频走 WebRTC |

### 上行

| 主题 | 内容 |
|---|---|
| `.../ack` | 每条命令的受理结果（`ok/code/message`），`teleop.cmd` 默认除外 |
| `.../event` | 执行结果与状态迁移：`goal_started/finished`、`mode_result`、`estop` |
| `.../telemetry` | 周期健康度：`ppp0`/IP、load、温度、内存、磁盘、模式、接管状态、**电池**、**底盘状态** |

`telemetry` 的 `power` / `chassis` 来自 `diagnostics_topic`（默认 `/diagnostics`），
由 `chassis_driver` 1 Hz 发布。未收到过诊断帧时两个字段为 `null`：

```json
{
  "device_id": "cerberus_01",
  "mode": "idle",
  "estop": false,
  "teleop": false,
  "power": {"batt_mv": 11210, "batt_v": 11.21, "batt_pct": 34},
  "chassis": {
    "state": "RUN", "flags": "LINK_OK,MOTION_EN", "fault_code": "NONE",
    "reset_reason": "POR", "link_alive": true,
    "us_age_ms": 40, "imu_age_ms": 30, "gps_fix": 1, "gps_sat": 9,
    "speed_left_mmps": 0, "speed_right_mmps": 0,
    "level": 0, "message": "ok"
  },
  "net": {"iface": "eth0", "ip": "192.168.1.20", "cellular": false},
  "cpu": {"load1": 0.8, "temp_c": 52.0},
  "mem": {"total_mb": 3800, "used_pct": 41.2},
  "disk_used_pct": 63.5
}
```

`level` 为 `diagnostic_msgs` 的级别（0=OK、1=WARN、2=ERROR），`batt_pct=null`
表示固件报电量未知（`batt_pct=0xFF`），`batt_mv=0` 表示 ADC 未就绪。
`diagnostics_topic` 可改成别的诊断源，null 说明话题名不匹配或底盘驱动没起。

### 已知边界

- `teleop.enable` 需要 `mode_manager` 正在运行，并确保 `teleop_topic` 与
  `mode_manager.source_teleop` 一致（默认均为 `cmd_vel_teleop`）。当前
  `mode_manager` 已有 `teleop` 模式；默认 `teleop_mode:=teleop` 会在接管时切换，
  但独立启动监控包不会自动启动任务层。整机远程控制可用
  `ros2 launch cerberus_bringup_cpp system.launch.py`。
- 跟随节点只在任务层以 `mode:=follow` 启动时创建。若先以 `idle` 启动任务层，
  之后仅通过 `mode.set`/`follow.start` 切到 follow 不会动态创建 `follow_person`，
  因而没有跟随目标发布者；整机演示入口默认以 follow 启动。
- `waypoint` 模式本身不是航点调度器。它只让仲裁器转发 Nav2 速度；需由
  `nav.goto_indoor` 或 `nav.waypoints` 等命令提供导航目标。
- 模式切换时 `mode_manager` 会在 `/cerberus/nav/cancel` 广播撤销通知，
  `remote_bridge` 收到后取消自己持有的目标；因此切到 idle/estop 不会留下
  仍在执行的旧导航。
- `task.resume` 是重发上次目标，不是断点续跑（Nav2 无此语义）。
- 室外经纬度导航未实现；`nav.goto_outdoor` 会返回 `UNSUPPORTED`。
- `media.*` 命令不承载视频。网页视频由 C++ `mjpeg_relay`（`cerberus_video_cpp`）
  提供，面板经同源 `/cam` 反代读取，见 `TOOLS/web/panel.py` 的 `_proxy_video`。
- `TOOLS/web/panel.py` 默认只监听 `127.0.0.1`，没有身份认证；若改为监听局域网，
  应限制在可信网络或 VPN，不要直接暴露到公网。

## 依赖

libmosquitto（`apt-get install libmosquitto-dev`）。原 Python 版用
python3-paho-mqtt，C++ 版直接用 libmosquitto。

## 与整机的接入

本包是**自包含**的：自己的 launch 起 `monitor_node` / `remote_bridge`，不 include 其他包。
若要在整机启动时一并拉起，需在 `cerberus_bringup_cpp` 里 include 本包的 launch
（按项目约定，包间联动只允许出现在 bringup 包）。

## 动作回执 ROS 副本（2026-12-21）

`ack()` / `event()` 除了 MQTT，现在还会在 `/cerberus/remote/feedback`（`std_msgs/String`）
发一份相同 JSON（多一个 `"type":"ack"|"event"` 字段）。供 `cloud_gateway` 判断动作
是否被接受、导航是否到达；不影响原 MQTT 通道。`goal_finished` / `goal_rejected` 事件
另外补了 `task_id` 字段，用来匹配是哪条云端动作的导航。
