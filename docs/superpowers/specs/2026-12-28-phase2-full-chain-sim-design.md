# 第二阶段：接口级全链路仿真 + 底盘固件行为近似模型 设计

日期：2026-12-28
状态：待评审
范围：`cerberus/sim/` 及本设计文档；`src/` 只读，不修改任何包。

## 1. 意图与背景

第一阶段（`cerberus/sim/`）已打通 Gazebo Classic 11 的建图/定位/Nav2 闭环：
`/odom`（`gazebo_ros_p3d` 真值）、`/scan`、`/imu`、相机插件、`slam_toolbox`、Nav2，
3 个目标点全部成功。它只覆盖了"导航/建图"。

用户要补两类实验：

1. **接口级全链路**：视觉、语音、云端/MQTT、监控探针、任务/跟随/探索等所有节点在仿真中跑起来，
   验证跨模块话题/服务/动作契约。
2. **底盘固件行为近似模型**：死区、dither、堵转、里程计误差等，仅用于算法鲁棒性验证；
   不能作为实车底盘调参依据。

已确认采用**方案 A：真实节点 + 接口替身**（见第 4 节）。

## 2. 目标

- 在无头 WSL2 上，用一条启动命令拉起"导航/建图 + 视觉/跟随 + 任务模式 + 语音(替身) + 云端(mock) +
  MQTT/远程桥接 + 监控探针 + 视频中继 + 真实底盘驱动 + pty 虚拟固件 + Gazebo 物理闭环"。
- 复用 `src/` 下的真实节点：`mode_manager`、`follow_person_node`、`explore_node`（可选）、
  `cloud_gateway_node`、`monitor_node`、`remote_bridge`、`ros_probe_cpp`、`mjpeg_relay`、
  `chassis_driver`、`byte_tracker_node`、`semantic_projection_node`。
- 仅对受硬件限制、x86 无法运行的环节提供 sim 替身：BPU 视觉检测（`sim_detector`）、
  语音输入/输出（`sim_voice_text` + 文本回执）、云端 HTTP（`mock_cloud_server`）、
  MQTT broker（`mini_mqtt_broker`）、底盘 MCU 固件（`sim_chassis_firmware`）。
- 每个子链路有自动化用例与可量化验收标准（第 8 节），并接入 `sim/scripts/` 回归脚本。
- 固件近似模型可开关：`firmware_model:=ideal|physical`，`ideal` 用于基线回归，`physical` 用于鲁棒性实验。

## 3. 非目标与反目标

- 不修改 `src/` 下任何包、URDF、launch、源码；所有扩展只新增在 `sim/`。
- 不做真实 BPU 推理性能、麦克风/扬声器、真实网络时延、电机机械特性的验收；
  这些只能在实机验证。
- 不把仿真固件近似参数（死区、dither、堵转阈值等）当作实车调参依据。
- 本阶段不验证 `ros_probe_cpp` 的 systemd 控制类 POST（`/stack/start|stop`、`/mapping/start|stop` 等）；
  先以 `--read-only` 跑通全部 GET 接口。控制路由留作后续可选。
- 不做 `cerberus_voice_cpp` 的真实推理/ALSA 运行，不做 `cerberus_vision_cpp/vision_node` 的 BPU 运行。
- 不追求照片级视觉检测精度；`sim_detector` 是接口级替身，输出格式与真实检测一致。

## 4. 方案对比与选择

| 方案 | 做法 | 取舍 |
|---|---|---|
| A. 真节点 + 接口替身（**选中**） | 尽量起 `src/` 真实二进制；只在缺少硬件处用 sim 替身；底盘用 pty 虚拟固件对接真实 `chassis_driver`，再与 Gazebo 闭环 | 覆盖最真，真实驱动的死区/dither/看门狗/协议都能跑到；工作量最大，需分阶段调试 |
| B. Python 仿真节点替身 | 所有业务节点都用 Python 按同话题模拟 | 快，但只验证"话题存在"，不验证真实节点契约，不符合"接口级全链路" |
| C. 真节点 + 简化底盘 | 业务节点真，底盘由 Python 仿真节点直接发 `/odom` 等，不跑 `chassis_driver`/串口协议 | 中等成本，但底盘驱动层未被验证，固件近似无法驱动真实死区/dither 逻辑 |

风险兜底：若 `byte_tracker_node` / `semantic_projection_node` 在 sim 独立编译遇到不可解依赖，
可降级为 Python 替身并在 `sim/README.md` 标注；其余部分仍按 A 执行。

## 5. 约束

- 环境：WSL2 Ubuntu 22.04，ROS 2 Humble，Gazebo Classic 11，无 `robot_localization`，无 GUI 默认。
- 工具缺失：`mosquitto`、`aplay`、`ffmpeg`、`edge-tts`、Python `paho`、`supervision` 均未安装；
  不自带需要 root/apt 的硬依赖（可选安装 `mosquitto` 但不作为前提）。
- 命令：`bash -lc 'source /opt/ros/humble/setup.bash; source build/native/install/setup.bash; source build/sim/install/setup.bash; ...'`，
  统一 `ROS_DOMAIN_ID=0`，用 `/usr/bin/python3`，不 source `.venv`。
- 每次测试前后调用 `sim/scripts/cleanup_sim.sh`；清理新增进程（mock 服务、broker、固件、检测器、cloud/monitor 等），
  用独立脚本避免 `pkill -f` 自匹配。
- 仿真中 `libgazebo_ros_diff_drive` 自带 odom 不可信，继续关闭其 odom；`p3d` 真值保留但 full 模式下改名为
  `/ground_truth/odom`，`/odom` 与 `odom→base_footprint` TF 在 full 模式下由 `chassis_driver` 提供。
- 资源：15G 内存；full 模式默认无头、相机分辨率/帧率保持现有较小值；测试串行执行，用例间清理。
- 不覆盖用户工作区已有未提交改动。
- 地图/定位基线：sim world 与实车 `cerberus_mapping/maps/room_1127_1827` 尺寸不一致，不加载实车地图。
  full 链路默认使用 `slam_toolbox` 在线建图（与第一阶段一致），Nav2/跟随/探针均消费该实时 `/map`；
  如需静态图 + AMCL，作为后续独立选项，不在本阶段验收内。

## 6. 设计

### 6.1 总体进程拓扑（full 模式）

```
Gazebo (gzserver, headless)
 ├─ /scan /imu /camera/rgb/image_raw /camera/depth/image_raw /camera/rgb/camera_info
 ├─ p3d -> /ground_truth/odom (30Hz，仅作真值比对，不参与导航)
 └─ diff_drive -> 接受 /cmd_vel（经 sim_chassis_bridge 换算/驱动）
        ▲
sim_chassis_bridge ◄── sim_chassis_firmware (pty 虚拟 MCU) ◄── chassis_driver (真实节点，串口=pty 从端)
        │                    ▲ 上行 100Hz 帧（速度/姿态/超声/电池/状态）
        └─ 读 Gazebo 位姿/关节轮速 ─┘
              │
              ├─ /odom /imu /gps/fix /ultrasonic/* /battery_state /diagnostics + odom→base_footprint TF
              └─ 服务 /chassis/estop /chassis/clear_fault

sim_camera_bridge: /camera/rgb/image_raw -> /camera/color/image_raw
                   /camera/rgb/camera_info -> /camera/color/camera_info
                   /camera/depth/image_raw (32FC1 m) -> /camera/depth/image_raw (16UC1 mm)
sim_detector: /camera/color/image_raw + camera_info + 动态目标真值 -> /cerberus/detections
byte_tracker_node(真实) -> /cerberus/tracks
semantic_projection_node(真实) -> /semantic_obstacles /semantic_obstacles_static /semantic_obstacles_disc

mode_manager(真实) —— /cerberus/mode/state, /cerberus/mode/set_mode, /cerberus/task/status
  ├─ follow_person_node(真实) -> cmd_vel_follow
  ├─ (waypoint/explore 由 Nav2 navigate_to_pose 驱动，经 mode_manager source_waypoint=cmd_vel)
  └─ mux 输出 cmd_vel_mux -> chassis_driver 的 cmd_vel（remap）

语音/云端:
sim_voice_text -> /cerberus/voice/text|intent|status|level ; /cerberus/mode/set_mode ; /cerberus/local_command
cloud_gateway(真实) <-> mock_cloud_server (HTTP 127.0.0.1:8300 /chat /ask)
  └─ /cerberus/voice/reply /cerberus/voice/say /cerberus/local_command ; tts_engine=none 不播放

远程/监控/视频:
monitor_node(真实) + remote_bridge(真实) <-> mini_mqtt_broker (127.0.0.1:1883)
  MQTT 下行 cerberus/cerberus_01/command -> remote_bridge -> mode/Nav2/estop/teleop
  -> /cerberus/remote/feedback (ack/event)
ros_probe_cpp(真实, --read-only --host 127.0.0.1 --port 8095) -> /status /maps /pose /map.png /modules /system
mjpeg_relay(真实) HTTP :8090 取 /camera/color/image_raw
slam_toolbox + Nav2(真实) 使用 /scan 与 odom→base_footprint TF
```

### 6.2 启动编排

- 新增 `sim/launch/full.launch.py`，统一入口，同时保留 `sim.launch.py` 现有行为。
- 定位/地图基线：full 模式默认 `use_slam:=true`（在线 SLAM），不加载实车地图；probe 的 `/map*` 接口读取
  该实时 `/map`。后续若要静态图 + AMCL 再单独加开关，本阶段不做。
- 开关（默认值按可用/无头设定，全部可由 launch 参数覆盖）：
  `use_slam`、`use_nav`、`use_task`、`task_mode`、`use_vision`、`use_follow`、
  `use_voice_sim`、`use_cloud`、`use_monitor`、`use_probe`、`use_video`、
  `use_chassis_driver`、`firmware_model`（`ideal|physical`）、`use_mock_cloud`、`use_mqtt_broker`。
- 复用原则：
  - 能直接 `IncludeLaunchDescription` 真实 launch 的优先：`cerberus_task_cpp/launch/task.launch.py`、
    `cerberus_mapping/launch/mapping.launch.py`（若需要轻量接管则直接用 slam_toolbox launch）、
    `cerberus_navigation/launch/navigation.launch.py`、`cerberus_monitor_cpp/launch/monitor.launch.py`。
  - 需要非默认 remap/参数覆盖时，在 sim launch 中直接启动同包可执行文件（`Node(package=..., executable=...)`），
    不修改 src launch。所有参数覆盖集中写在 `sim/config/*.yaml` 或 launch 参数里。
  - `use_task:=true` 时 `chassis_driver` 的 `cmd_vel` remap 到 `cmd_vel_mux`；`mode_manager` 源话题/输出保持真实
    `task_params.yaml`（可覆盖 `params_file` 提供 `sim/config/task_params.sim.yaml`，仅当必需时）。
- 启动顺序与等待：沿用 `sim.launch.py` 的 TimerAction/条件方式；在 full 模式下用脚本
  （`sim/scripts/full_stack_test.py`）等待关键话题/服务/action 就绪后再发测试激励，不在 launch 里堆长延时。
- 所有 sim 新节点命名为 `sim_*`，与真实节点区分，便于 cleanup。

### 6.3 传感器与视觉链路

1. **相机话题对齐（`sim_camera_bridge`，Python 节点）**
   - 输入：`/camera/rgb/image_raw`（`rgb8`）、`/camera/rgb/camera_info`、`/camera/depth/image_raw`（Gazebo 发布 `32FC1`，单位米）。
   - 输出：`/camera/color/image_raw`（`rgb8`，header 保留 `camera_link` 或真实光学 frame）、
     `/camera/color/camera_info`、`/camera/depth/image_raw`（`16UC1`，毫米；`0` 表示无效/超量程）。
   - 目的：`follow_person_node`、`semantic_projection_node`、`mjpeg_relay`、probe 都用实机话题名和编码。
     是否补 `camera_color_optical_frame` 等 TF 链：若真实检测/投影依赖光学 frame，由 sim bridge 发布静态 TF
     或改写 header，保持与实机一致。构建前先以 `semantic_projection_node` 的 TF 查询确认。
2. **动态目标（人）**
   - 在 Gazebo 世界放一个可移动模型（`person_sim`：简单圆柱/胶囊 + 标记色），默认**带 collision、可被 `/scan` 激光扫到**
     （与真实人体一致，跟随/避障用例里雷达和语义障碍都能看到人，机器人接近时受距离控制不会穿模）。
   - 由 `sim_target_driver` 节点按脚本轨迹移动：采用运动学 `set_model_state`/model 位姿设置（不依赖模型动力学），
     位姿真值同时发布到 `/sim/person_pose` 供 `sim_detector` 投影。
   - 提供 `ghost:=true` 选项：去掉 collision 且不被激光扫到，仅视觉/深度可见，用于隔离验证
     `sim_detector → semantic_projection → Nav2` 的纯视觉障碍链路。
   - 轨迹可配置（静止、直线走近/走远、横向、绕行），用于跟随测试与避障测试。
   - 默认只在需要视觉/跟随的用例中 spawn，避免干扰导航用例。
3. **`sim_detector`（Python 节点，替代 BPU `vision_node`）**
   - 订阅 `/camera/color/image_raw`、`/camera/color/camera_info`，以及目标真值位姿（`sim_target_driver` 经 ROS 话题
     `/sim/person_pose` 发布）。
   - 用相机内参与 TF 把 person 模型包围盒投影成像素 bbox，发布 `/cerberus/detections`
     （`DetectionArray`，含 `class_id/class_name="person"`、`confidence`、bbox、header）。
   - 可选噪声注入参数（置信度抖动、bbox 抖动、随机丢帧、目标遮挡时不出框）用于鲁棒性实验；
     默认关闭以保证可复现。
   - 当 `use_vision` 关闭时不启动；`set_vision`/`enable_classes` 参数与真实节点语义一致（可选实现服务
     `/cerberus/vision/set_vision`，供 task/云端调用）。
4. **真实 `byte_tracker_node`、`semantic_projection_node`**
   - `src/cerberus_vision_cpp/CMakeLists.txt` 因无 hbDNN 整体 `return()`，两个节点未编译，但源码不依赖 hbDNN。
   - 在 `sim/` 新增独立 CMake 包（如 `sim/vision_ext/CMakeLists.txt`，包名 `cerberus_sim_vision_ext`），
     只引用 `src/cerberus_vision_cpp/src/{byte_tracker_main,byte_tracker_node,byte_track,kalman_filter}.cpp` 与
     `src/cerberus_vision_cpp/src/semantic_projection_node.cpp`，include 源目录头文件，依赖 `cerberus_msgs` 等；
     用 `colcon build --base-paths sim` 一起编译安装。**不改 src**。
   - 编译失败或依赖不满足时的兜底：在 `sim/cerberus_sim` 内用 Python 复刻其输出接口（标注非真实节点）。

### 6.4 语音与云端

1. **`sim_voice_text`（Python 节点，替代 `cerberus_voice_cpp`）**
   - 行为对齐真实语音节点对外的 ROS 接口：
     - 发布 `/cerberus/voice/text`（识别文本）、`/cerberus/voice/intent`（`{text, mode}`）、
       `/cerberus/voice/status`（`awake/consult/cmd/thinking/speaking/idle` 事件）、`/cerberus/voice/level`（约 5Hz JSON 占位）。
     - 提供文本注入入口：ROS 话题参数 `/sim/voice_input`（`std_msgs/String`，带简单前缀约定如 `cmd:follow`、`ask:...`），
       或测试脚本直接调用的 service；测试脚本用 `ros2 topic pub`/rclpy 发文本即可模拟说话。
     - 本地模式命令（如 `跟随`/`导航` 等）经 `/cerberus/mode/set_mode`（`cerberus_msgs/srv/SetMode`）下发；
       非命令文本按真实流程发布 `consult` 状态并等待 `cloud_gateway` 处理。
     - 订阅 `/cerberus/voice/reply`、`/cerberus/voice/gateway_state`，在回复后把状态回到 `awake`；
       提供 `/cerberus/voice/release_mic`（`std_srvs/srv/SetBool`）响应（半双工借麦）。
     - 不访问 ALSA/模型；不要求真实音频。
2. **`mock_cloud_server`（Python HTTP 服务）**
   - 监听 `127.0.0.1:8300`（可配），实现 `POST /chat` 与 `POST /ask`；`/chat` 返回
     `{reply, speak, actions[], end_session}` 格式（见 `cerberus_cloud_cpp/README.md`）。
   - 默认规则：按请求文本关键词返回可配置动作（如"带我去饮料区"→ `nav.goto_poi`；"开始跟随"→ `follow.start`；
     "停止"→ `nav.cancel`/`follow.stop`；普通问答→纯 `reply`）。规则表放 `sim/config/mock_cloud_rules.yaml`。
   - 记录请求日志（`sim/logs/mock_cloud_requests.jsonl`）供自动化断言；支持固定故障注入（超时/5xx/404 回退 `/ask`）。
3. **`cloud_gateway`（真实节点）**
   - 用 `Node(package='cerberus_cloud_cpp', executable='cloud_gateway_node')` 启动，参数：
     `cloud_url:=http://127.0.0.1:8300`、`tts_engine:=none`（跳过 TTS 与 `aplay`，仍发布 `/cerberus/voice/reply`）、
     `playback_device:=` 空/占位、`enabled:=true`、`chat_enabled:=true`、`maps_dir` 指向 sim 配置或真实 map 目录、
     `confirm_required` 按用例设置。
   - 本机缺少 `ffmpeg`/`aplay` 不影响文本链路；若代码在 `tts_engine=none` 时仍尝试生成音频，需用参数核对并
     （在 sim 侧通过参数/环境变量）绕过，不改 src。构建阶段确认确切参数名/行为。

### 6.5 远程监控、MQTT 与探针

1. **`mini_mqtt_broker.py`（Python 最小 MQTT 3.1.1 broker）**
   - 监听 `127.0.0.1:1883`，支持匿名 CONNECT/CONNACK、SUBSCRIBE/SUBACK、PUBLISH（QoS 0/1，QoS1 回 PUBACK）、
     PINGREQ/PINGRESP、DISCONNECT；支持 `#`/`+` 通配符路由；记录 publish 日志便于断言。
   - 不实现 TLS/QoS2/retain 完整语义（本阶段不需要）；若环境已有 `mosquitto` 可参数切换使用。
2. **`monitor_node` + `remote_bridge`（真实节点）**
   - 从 `cerberus_monitor_cpp` 启动（可复用 `monitor.launch.py` 或直接起两个可执行文件），参数覆盖：
     `broker_host:=127.0.0.1`、`broker_port:=1883`、`device_id:=cerberus_01`、`qos:=1`、`username/password` 空。
   - 验证上行：`cerberus/cerberus_01/task_status`、`cerberus/cerberus_01/position`（从 `/odom` 等来的遥测）。
   - 验证下行：向 `cerberus/cerberus_01/command` 发统一 JSON 信封命令（如 `mode.set`、`mode.get`、
     `nav.goto_indoor`、`teleop.*`、`safety.estop`），断言 `/cerberus/remote/feedback` 的 `ack`/`event`
     以及对应动作（mode 切换、Nav2 目标、急停服务调用、teleop 速度）。
   - 测试脚本用纯 Python socket 实现最小 MQTT 发布/订阅客户端（不依赖 `paho`），或复用 broker 端日志。
3. **`ros_probe_cpp`（真实节点，只读模式）**
   - 启动：`ros_probe_cpp --host 127.0.0.1 --port 8095 --read-only`（node name 由程序决定；需在实现阶段确认）。
   - 测试脚本请求并校验 JSON：
     - `GET /status`、`/maps`、`/map/meta`、`/map.png`（校验 PNG 头/尺寸）、`/pose`（与 TF/odom 一致）、
       `/modules`、`/system`、`/scan.json`（若存在）等只读路由。
   - 地图相关路由需在已建图/加载地图后验证；也可用第一阶段 slam 产出的 `/map` 验证。
   - 控制路由（POST）本阶段不验收，`--read-only` 下断言返回拒绝/只读响应即可。
4. **`mjpeg_relay`（真实节点）**
   - 启动 `ros2 run cerberus_video_cpp mjpeg_relay`（参数 `host=127.0.0.1`、`port=8090`、`topic=/camera/color/image_raw`）。
   - 用例：HTTP 取快照/流（确认实际路由名，如 `/` 或 `/snapshot`），断言返回 JPEG 且受 `/camera/color/image_raw` 驱动。

### 6.6 底盘固件近似模型与闭环

**目标**：让真实 `chassis_driver` 通过 pty 与"虚拟 MCU 固件"对话，同时让虚拟固件与 Gazebo 物理世界闭环，
从而 `/odom`、`/imu`、`/ultrasonic/*`、`/battery_state`、`/diagnostics` 全部由真实驱动发布，且受固件行为影响。

1. **pty 虚拟固件（`sim_chassis_firmware.py`）**
   - 用 `pty.openpty()` 创建主/从端（或 `socat` 不可用时用 Python pty），把从端路径（如 `/tmp/cerberus_chassis_pty`）
     通过 launch 参数 `port:=<pty_slave>` 传给 `chassis_driver`（真实 `port` 参数支持任意路径）。注意 `chassis_driver` 以 115200
     打开串口；pty 为原始字节流，需设 raw 模式，不依赖波特率。
   - 协议复用 `TOOLS/bench/chassis_cpp_e2e.py` 的做法，编解码用仓库根 `x5_protocol.py` 的 `parse_down`/`build_up`/`FrameStreamParser`。
   - 上行 100Hz 帧：`seq/t_ms/state/flags/speed_left/speed_right/yaw/pitch/roll/us_left|center|right/us_age/
     gps_fix/gps_sat/lon/lat/alt/fault_code/reset_reason/imu_age/rx_err_cnt/tx_drop_cnt/batt_mv/batt_pct`。
   - 固件状态机（与 `x5_protocol.py` 安全语义一致）：
     - `ENABLE`（bit0）→ RUN；`ESTOP_LATCH`（bit3）锁存急停，`CLEAR_ESTOP`（bit1）解除；`CLEAR_FAULT`（bit4）清故障。
     - 下行 TTL 过期（默认 20×10ms，夹在 [5,100]）→ 视为无效命令；>500ms 无合法帧 → `LINK_LOST` 安全停车。
     - 轮速命令裁剪到 ±500 mm/s（原始 ±2000）；加速度斜坡（加速 500 mm/s²、减速 1000 mm/s²）；
       反向保护（轮子仍在正转时不允许立即反向驱动）；原地转向限速 50%（`CHASSIS_PIVOT_SCALE`）。
     - 固件行为近似项（`firmware_model=physical` 时启用，参数可调、记录在案，仅供仿真）：
       低轮速死区（电机不转，阈值 mm/s）、静摩擦/启动滞后、轮速噪声与延迟、打滑/堵转（可注入堵转条件：
       轮子被卡住时上行速度=0、电流/故障可选）、电池电压随负载压降、里程计编码器量化误差/比例误差。
   - **两层职责划分（默认决定）**：
     - 固件层模拟"电机/机械的真实非理想"：死区、静摩擦、斜坡、反向保护、堵转、噪声/延迟、编码器误差。
     - `chassis_driver`（真实代码）保留实车默认的死区补偿、在线死区估计与 dither（`wheel_deadband_mmps`、
       `wheel_deadband_floor_mmps`、`wheel_dither_enabled`、`wheel_dither_pulse_frames`）。
     - `firmware_model=ideal` 作为干净基线：固件侧所有非理想项置 0/关闭，**同时** driver 侧通过参数覆盖
       `wheel_deadband_mmps:=0`、`wheel_deadband_floor_mmps:=0`、`wheel_dither_enabled:=false`，排除补偿层影响。
     - `firmware_model=physical`：固件非理想项启用，driver 用实车默认参数（补偿 + dither）形成"真实串联"；
       另提供 `driver_compensation:=true|false` 消融开关，可分别验证"固件死区单独作用"与"driver 补偿后效果"。
       这些参数只用于仿真对照实验，不用于实车调参。
   - 编码器/姿态来源（闭环）：固件上行轮速应来自 Gazebo 中机器人实际运动（而非指令），
     由 `sim_chassis_bridge` 读 Gazebo 轮关节角速度或 base 速度，按轮半径/轮距换算回左右轮速与 yaw，
     再叠加固件模型里的编码器误差/量化；这样 `/odom`（`chassis_driver` 积分）与 Gazebo 真值有可解释偏差。
2. **`sim_chassis_bridge`（与固件同进程或独立节点）**
   - 从 Gazebo 获取机器人真实状态：优先读 Gazebo 轮关节速度（`gazebo_ros_joint_state_publisher` 或
     `gz topic`/`/gazebo/model_states`）；若轮关节速度读取成本高，可用真值 `/ground_truth/odom` 位姿差分求
     左右轮速，作为编码器反馈（对比两种精度）。姿态 yaw 取 Gazebo 真值（模拟 IMU）+ 可选噪声/漂移。
   - 将固件输出的轮速目标转换为 Gazebo 驱动：继续使用 `diff_drive` 的 `/cmd_vel` 等效接口（由左右轮速反算
     v/w），或直接调用关节控制插件。由于现有 `libgazebo_ros_diff_drive` 的 cmd_vel 响应实测可用（已验证 0.2m/s 移动），
     优先用 `/cmd_vel`→轮关节，并在 bridge 中把物理限幅/死区后的轮速作为 Gazebo 速度指令，使仿真运动反映固件行为；
     同时避免与 `mode_manager`/Nav2 发出的 `/cmd_vel` 直接冲突（见 6.7 话题统一）。
   - 真值保真：p3d 改成 `/ground_truth/odom` 并保留 `odom` frame 或 `ground_truth` frame（不改 TF 发布，仅话题改名），
     用于对比 `/odom` 误差；`use_chassis_driver:=false` 时回退第一阶段形态（p3d 发 `/odom` + `odom_tf` 节点）。
3. **full 模式下 odom/TF 源切换**
   - `chassis_driver` 参数 `publish_tf:=true`，由它发布 `odom→base_footprint`；此时不启动 `odom_tf` 节点，p3d 不发 `/odom`。
   - SLAM/Nav2/探针/cloud 都消费 `/odom` 与 TF；`/ground_truth/odom` 仅测试断言用。
   - 第一阶段 `sim.launch.py` 默认（`use_chassis_driver:=false`）保持原行为不变，保证已有用例继续通过。
4. **状态/传感器**：
   - `/imu` 来自 chassis_driver（由固件上行 yaw/pitch/roll 构造）还是 Gazebo imu 插件？full 模式下为避免双发布冲突，
     关闭 Gazebo imu 插件发布，由 `chassis_driver` 发布 `/imu`；SLAM/Nav2 使用驱动 IMU（必要时 remap/重命名插件话题）。
   - `/ultrasonic/*`、`/battery_state`、`/diagnostics` 由 chassis_driver 发布，固件上行给合理仿真值（超声可用固定值或
     按近处目标距离近似）。
5. **驾驶/任务对接**
   - `chassis_driver` 的 `cmd_vel` remap 到 `cmd_vel_mux`（与真实 `bringup.launch.py use_task:=true` 一致），
     `mode_manager` 按真实 `task_params.yaml` 工作（follow→cmd_vel_follow、waypoint→cmd_vel、teleop→cmd_vel_teleop、输出 cmd_vel_mux）。
   - Nav2 控制器输出 `cmd_vel`；waypoint 模式下由 `mode_manager` 把 `cmd_vel` 透传到 `cmd_vel_mux`，
     确保 Nav2 速度也要经仲裁器。
   - `explore_node` 复用真实节点/launch 配置（可选项，验收为探索状态发布与 Nav2 目标下发）。

### 6.7 新增文件规划

```
sim/
  launch/
    full.launch.py              # full 模式总入口（所有开关、节点编排、参数覆盖）
    robot.launch.py / sim.launch.py  # 保留；robot.launch.py 增加可选 ground_truth odom 话题参数
  config/
    sim_full.yaml               # 可复用的参数覆盖（cloud/monitor/probe 等按节点）
    mock_cloud_rules.yaml       # mock 云端规则
    firmware.yaml               # physical 固件模型参数（死区/噪声/堵转/延迟）
    person_trajectory.yaml      # 动态目标轨迹
  models/person_sim/model.sdf   # Gazebo 动态目标模型（视觉可见）
  vision_ext/CMakeLists.txt ... # 从 src 源码编译 byte_tracker_node / semantic_projection_node（只读引用）
  cerberus_sim/
    scripts/
      sim_camera_bridge.py
      sim_detector.py
      sim_target_driver.py
      sim_voice_text.py
      mock_cloud_server.py
      mini_mqtt_broker.py
      sim_chassis_firmware.py
      sim_chassis_bridge.py
  scripts/
    full_regression.py          # 统一回归：视觉/跟随、语音/云端、MQTT/探针/视频、底盘固件
    test_*.py                   # 各子链路自动化用例
    cleanup_sim.sh              # 扩展清理新增 sim_* 节点/服务
  README.md                     # 更新第二阶段用法、实测结果、限制
```

（`setup.py` 注册新的 console_script 或按现有方式作为脚本运行；与现有 ament_python 包结构保持一致。）

### 6.8 分阶段实施与验收

| 阶段 | 内容 | 验收（自动化脚本断言） |
|---|---|---|
| P0 基础设施 | `sim_camera_bridge`、full launch 骨架与开关、cleanup 扩展 | `/camera/color/image_raw`、`/camera/color/camera_info`、`/camera/depth/image_raw`（16UC1 mm）在 10Hz 左右稳定收到；`semantic_projection_node` 能起且不报深度编码/内参/TF 错误；第一阶段 `sim_smoke.py`、`sim_nav_test.py` 仍 PASS |
| P1 视觉/跟随 | 动态目标模型与轨迹、`sim_detector`、byte_tracker/semantic_projection、`mode_manager` + `follow_person_node` | `/cerberus/detections`、`/cerberus/tracks`、`/semantic_obstacles` 持续收到；`SetMode follow` 后机器人朝目标移动并保持在设置距离附近（给出距离误差/时长阈值）；目标停止机器人停止；取消/切 idle 停下；`follow.start` 远程命令同链路 |
| P2 语音/云端/视频 | `sim_voice_text`、`mock_cloud_server`、`cloud_gateway_node`、`mjpeg_relay` | 注入"开始跟随"→`/cerberus/voice/text`、`intent`、mode 切换与 `task/status` 变化；注入咨询文本→mock `/chat` 收到请求且 `/cerberus/voice/reply` 输出回复；mock 返回 `actions` 时对应动作生效（如 `nav.cancel`/`follow.stop`）；`/ask` 回退（404/405）路径可用；`mjpeg_relay` HTTP 返回 JPEG 且随相机话题更新 |
| P3 远程/探针 | `mini_mqtt_broker`、`monitor_node`、`remote_bridge`、`ros_probe_cpp --read-only` | broker 日志看到 `task_status`/`position` 上行；下行 `mode.get`/`mode.set`/`nav.cancel`/`teleop.*`/`safety.estop` 得到 `ack`/`event` 且产生对应 ROS 效果（如 estop 服务调用、teleop 速度、mode 变化）；probe GET 路由返回 200+合法 JSON/PNG，pose 与当前 odom/TF 一致；`--read-only` 下 POST 被拒 |
| P4 底盘闭环 | pty 虚拟固件 + 真实 `chassis_driver` + Gazebo 闭环、odom/TF 切换、physical 模型 | full 模式下 `/odom`、`/imu`、`/ultrasonic/*`、`/battery_state`、`/diagnostics` 由 `chassis_driver` 发布且频率正常；`cmd_vel` 下发后 Gazebo 真值移动、`/odom` 记得住且与 `/ground_truth/odom` 的误差可量化；`chassis/estop` 触发 ESTOP 锁存、清除恢复；`wheel_deadband_mmps`+`wheel_dither_enabled` 在 `physical` 下体现（低速死区/抖振前后运动差异）；`firmware_model=ideal` 基线移动正常；堵转注入时轮速为 0/故障可观测；Nav2 在 full 模式下目标点仍成功（或记录与第一阶段差异） |
| P5 回归/文档 | `full_regression.py` 串联、README 更新 | 一条命令跑完所有用例输出 PASS/FAIL 与日志；README 列命令、实测结果、已知限制与坑 |

各阶段测试默认无头、`ROS_DOMAIN_ID=0`、串行执行，测试前后 cleanup；耗时可较第一阶段长，脚本设超时与进程清理保证
失败不残留。

## 7. 什么留给构建者决定

- `sim_detector` 的具体投影/包围盒实现细节与噪声参数接口；Gazebo 动态目标的移动实现方式。
- `sim_camera_bridge` 是否需发布光学 frame TF 以适配 `semantic_projection_node`/`follow_person_node`，以实测 TF 查询为准。
- `mock_cloud_server` 的默认规则集与端口选择（默认 8300）。
- `mini_mqtt_broker` 的协议实现细节；是否允许可选调用已安装的 mosquitto。
- `sim_chassis_firmware` 内部物理参数默认值（仅仿真近似）与轮速反馈取自 Gazebo 关节速度还是真值差分。
- 新增节点的具体 Python 模块划分、CLI 参数风格、日志格式。
- 若 `byte_tracker_node`/`semantic_projection_node` 独立编译失败时的替代实现与降级说明方式。
- 测试阈值（距离误差、时序）先按第一阶段经验设保守值，实测后更新并记录在 README。
