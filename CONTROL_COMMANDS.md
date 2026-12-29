# Cerberus 工程控制命令手册

本文按当前 ROS 2 工程实际实现整理，包含启动、底盘、导航、建图、视觉、
监控/MQTT 和常用排查命令。命令默认在机器人本机执行，ROS 2 发行版为
Humble，工作区为 `~/ros2_ws`。

目标平台为 D-Robotics RDK X5（RDK X5 V1.0，8 TOP BPU），运行 Ubuntu 22.04、
ROS 2 Humble、aarch64；本手册的资源状态和性能数据均以该机为准（原
Orange AI Pro 8 TOP 的旧数据已随迁移作废，X5 实测见 TOOLS/migrate_x5/README.md）。
板端登录用户为 root。

> **功能边界：** 底盘速度控制、软件急停、Nav2 导航、视觉运行时控制和远程
> 命令执行均有实现。`cerberus_task_cpp` 可选提供速度仲裁和跟随模式；`waypoint` 无内置调度器，由语音/远程（`remote_bridge`）下发目标。（原 `patrol` 巡检模式已随"商场导购"方向调整移除，历史见 `Ai` 分支。）`remote_bridge` 在 `with_bridge:=true` 时可直接调用
> Nav2 室内单点/航点动作，并处理遥控和底盘安全命令；基础 `monitor_node` 仍只
> 转发 `TaskCommand` 消息。网页控制台位于 `TOOLS/web/panel.py`，视频走单独的
> MJPEG 服务；建图全生命周期（起停/实时预览/保存/列表/删除）与系统总览由
> 本机探针 `cerberus_probe_cpp` 的 `ros_probe_cpp` 提供，控制台经 `/probe/*` 反代访问。
> 室外 GPS/RTK 融合和经纬度导航尚未实现。

## 0. 打开终端与查看命令

从开发机连接开发板时，在开发机终端运行（将占位符换成板端可达的地址）：

```bash
ssh root@<开发板IP>
```

开发板 IP 走车的 Tailscale 地址（当前 `100.103.205.8`）；本地直连同理。

确认提示符已进入开发板后，在每个新板端终端加载 ROS、TROS 和工作区环境
（X5 的 BPU 运行时来自 TROS，`/opt/tros/humble` 必须 source，否则视觉包找不到
`libdnn`）：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

确认当前终端确实在板端，并查看系统、CPU、内存和磁盘：

```bash
hostname
tr -d '\0' </proc/device-tree/model; echo
uname -a
cat /etc/os-release
lscpu | grep -E 'Architecture|CPU\(s\)|Core|Thread'
free -h
df -h /
```

检查 RDK X5 的 TROS/BPU 运行时、ROS 发行版和运行中的节点：

```bash
printf 'ROS_DISTRO=%s\n' "$ROS_DISTRO"
ls -d /opt/tros/humble && ls /usr/include/dnn/hb_dnn.h /usr/lib/libdnn.so
ros2 pkg list | grep '^cerberus'
ros2 node list
```

`ros2 node list` 只显示当前 ROS 域中正在运行且可发现的节点；空列表不代表
软件包未安装。没有活动节点时，可继续用 `ros2 pkg list` 和 `ros2 pkg prefix`
检查安装情况。

列出已安装的包/启动文件/参数：

```bash
ros2 pkg list | grep '^cerberus'
ros2 pkg executables cerberus_chassis_cpp
ros2 pkg executables cerberus_monitor_cpp
ros2 pkg executables cerberus_task_cpp
ros2 launch <包名> <启动文件>.launch.py --show-args
```

`ros2 launch` 运行的是当前已安装的工作区版本。如果 `--show-args` 与本文或
`src/` 下启动文件不一致，先重新构建再使用：

```bash
cd ~/ros2_ws
colcon build --packages-up-to cerberus_bringup_cpp
source install/setup.bash
```

如需使用可选任务层，单独确认/构建该包：

```bash
ros2 pkg prefix cerberus_task_cpp
ros2 pkg executables cerberus_task_cpp
cd ~/ros2_ws
colcon build --packages-up-to cerberus_task_cpp
source install/setup.bash
ros2 launch cerberus_task_cpp task.launch.py --show-args
```

查看当前节点、话题、服务、动作和参数：

```bash
ros2 node list
ros2 topic list
ros2 service list
ros2 action list
ros2 param list /chassis_driver
ros2 param dump /chassis_driver
```

结束某个 launch 时，在启动它的终端按 `Ctrl+C`。不要用 `killall` 等按进程名
批量杀进程的方式停止机器人节点。

## 1. 整机启动

### 默认定位导航

```bash
ros2 launch cerberus_bringup_cpp bringup.launch.py
```

默认启动底盘、雷达、相机/视觉、EKF、定位和 Nav2；启动按阶段延时。默认
`slam_map` 前缀是 `room_1025`，但当前工程只提供该房间的 `.yaml/.pgm/.pbstream`，
没有 SLAM Toolbox 必需的 `.posegraph/.data`，所以默认会提示并回退到 AMCL。
工程中有完整 SLAM Toolbox 地图的示例是 `room_1029`：

```bash
ros2 launch cerberus_bringup_cpp bringup.launch.py \
  localization:=slam_toolbox \
  slam_map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1029 \
  rviz:=true
```

此模式自动尝试用同前缀 `room_1029.yaml` 发布全局 `/map`。需要 AMCL 加静态
地图时显式启动：

```bash
ros2 launch cerberus_bringup_cpp bringup.launch.py \
  localization:=amcl \
  map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1029.yaml
```

SSH/远程桌面需要自动选择图形显示时，可用 `mapping.sh` 包装器（自动挑 GLX 显示，
默认建图用 `slam_toolbox`，与网页「开始建图」走同一个 `mapping.launch.py`）：

```bash
cd ~/ros2_ws
./mapping.sh rviz:=true
```

注意：`mapping.sh` 是**建图**入口，和常驻的 `cerberus-stack.service` 互斥
（会抢雷达串口和 `odom->base_footprint` TF）。整机栈在跑时脚本会直接拒绝启动，
请先 `sudo systemctl stop cerberus-stack`，建图完成后再
`sudo systemctl start cerberus-stack`；网页「开始建图」会自动做这套互斥。
整机定位导航入口请用 `ros2 launch cerberus_bringup_cpp bringup.launch.py`（见下）。

只启动底盘、雷达、传感器等而不启动 Nav2：

```bash
ros2 launch cerberus_bringup_cpp bringup.launch.py use_navigation:=false
```

只在确认不需要相机语义避障时，才关闭相机和视觉以节省计算资源：

```bash
ros2 launch cerberus_bringup_cpp bringup.launch.py \
  use_vision:=false use_camera:=false
```

关闭后 `/semantic_obstacles` 不再提供视觉识别的人/椅子等障碍信息，避障只剩
激光雷达平面；不要在依赖视觉避障的环境使用该配置。

如果相机已在另一个终端启动，可以让 bringup 不重复启动它：

```bash
ros2 launch cerberus_bringup_cpp bringup.launch.py use_camera:=false
```

启动 RViz：

```bash
ros2 launch cerberus_bringup_cpp bringup.launch.py rviz:=true
```

覆盖地图和初始位姿示例：

```bash
ros2 launch cerberus_bringup_cpp bringup.launch.py \
  localization:=amcl \
  map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1029.yaml \
  initial_pose:="1.2,-0.5,90"
```

`initial_pose` 格式为 `x,y,yaw`：位置单位米，yaw 单位度、逆时针为正。AMCL
当前参数文件默认初始位姿为 `(0,0,0)`；只有机器人确实摆在地图原点且朝向一致时
才能依赖该默认值。也可在 RViz 使用 “2D Pose Estimate” 设置实际位姿。

SLAM Toolbox 定位要传不带扩展名的 posegraph 前缀：

```bash
ros2 launch cerberus_bringup_cpp bringup.launch.py \
  localization:=slam_toolbox \
  slam_map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1029 \
  rviz:=true
```

Localization 会用扫描匹配修正初始位姿，但不等于完全没有起点的全图自动重定位。
SLAM Toolbox 定位需要地图中的启动参考位姿；当前 bringup 没有配置
`map_start_pose`，启动日志可能出现 `Map starting pose not specified`。机器人
起点未知时，先在 RViz 用 “2D Pose Estimate” 大致标出车的位置和朝向，再确认
激光与地图对齐后导航；不要把未经确认的 `(0,0,0)` 当通用初始位置。

AMCL 或 SLAM Toolbox 已启动后，也可用工程脚本设置初始位姿：

```bash
ros2 run cerberus_bringup_cpp set_initial_pose \
  --ros-args -p pose:="1.20,-0.50,90"
```

启动时序/传感器帧率可覆盖：

```bash
ros2 launch cerberus_bringup_cpp bringup.launch.py \
  chassis_delay:=6.0 lidar_delay:=12.0 camera_delay:=16.0
```

> **相机帧率不能随便降。** Astra Pro Plus 的 UVC 只支持 `640x480@30`
> 这一档 MJPEG。`color_fps` 给 `20`/`15`/`10` 都会让驱动报
> `set uvc ctrl error Invalid mode` 后**段错误退出**（exit code -11），
> 现象是节点没起来、foxglove 上没有图像、视觉拿不到输入。所以
> `color_fps` 和 `depth_fps` 默认值都是 `30`，不要改。要降 CPU 调
> `vision` 的 `infer_interval`（30fps 下取 3 = 推理 10Hz）。
> 深度帧率写其他值会被驱动静默回退到 30，所以写 30 免误导。

不要为方便随意设置 `stagger:=false`：分步启动是为了降低上电电流峰值。常用
启动参数如下；完整参数可用 `--show-args` 查看。

| 参数 | 默认值 | 用途 |
|---|---:|---|
| `use_navigation` | `true` | 是否启动 Nav2 |
| `use_task` | `false` | 是否启用可选任务/速度仲裁层；启用后底盘改订 `cmd_vel_mux` |
| `task_mode` | `idle` | 任务层初始模式：`idle/follow/waypoint/estop` |
| `use_ekf` | `true` | 是否用轮速和 IMU 发布融合里程计 TF |
| `use_vision` / `use_camera` | `true` / `true` | 视觉处理/深度相机开关；follow 会强制开启 |
| `use_point_cloud` | `false` | 相机配准点云；默认关闭以节省带宽和 CPU |
| `use_semantic_projection` | `true` | 是否将视觉障碍投影到 Nav2 代价地图 |
| `color_fps` / `depth_fps` | `30` / `30` | 相机彩色/深度帧率；本设备只支持 640x480@30，不要降 |
| `localization` | `slam_toolbox` | `slam_toolbox` 或 `amcl` |
| `slam_map` | 默认房间前缀 | SLAM Toolbox `.posegraph`/`.data` 前缀 |
| `map` | 默认地图 YAML | AMCL 使用的地图 YAML |
| `global_map` | 空 | SLAM Toolbox 定位配对的全局栅格 YAML；默认尝试 `<slam_map>.yaml` |
| `initial_pose` | 空 | 初始位姿 `x,y,yaw` |
| `follow_force_nav2` | `true` | follow 默认强制使用 Nav2；局部跟随时按第 4 节设置为 `false` |
| `task_delay` | `44` 秒 | 任务层启动延时，安排在 Nav2 之后；仅 `use_task:=true` 时有用 |
| `rviz` | `false` | 是否启动 RViz |
| `stagger` | `true` | 是否按启动延时分步启动 |
| `chassis_delay` / `lidar_delay` | `6` / `12` 秒 | 底盘/雷达延时 |
| `camera_delay` / `ekf_delay` | `16` / `18` 秒 | 相机/EKF 延时 |
| `vision_delay` / `slam_delay` | `20` / `22` 秒 | 视觉/SLAM 延时 |
| `navigation_delay` / `rviz_delay` | `26` / `34` 秒 | Nav2/RViz 延时 |
| `set_pose_delay` | `38` 秒 | 自动设置初始位姿的延时 |
| `backend` | `cartographer` | 雷达后端配对配置；建图启动时使用 |

`use_global_map` 是 bringup 内部开关，一般不需要手动设置。

## 2. 底盘与安全控制

### 单独启动底盘

```bash
ros2 launch cerberus_chassis_cpp chassis_driver.launch.py
```

常用覆盖参数：

```bash
ros2 launch cerberus_chassis_cpp chassis_driver.launch.py \
  port:=/dev/ttyS1 baud:=115200 track_mm:=324 \
  cmd_timeout:=0.5 publish_tf:=false \
  cmd_vel_topic:=cmd_vel
```

启用 EKF 时必须 `publish_tf:=false`，避免底盘和 EKF 同时发布
`odom -> base_footprint`。底盘配置文件还包括 `odom_rate`、`imu_rate`、
`gps_rate`、`ultrasonic_rate`、`battery_rate`、`seq_file` 和 `imu_invert_yaw`；
这几个发布频率可在参数 YAML 中调整。若单独启用 `cerberus_task_cpp`，底盘速度输入必须改为
`cmd_vel_mux`，否则仲裁器输出无人接收：

```bash
ros2 launch cerberus_chassis_cpp chassis_driver.launch.py \
  cmd_vel_topic:=cmd_vel_mux publish_tf:=false
```

### 速度控制

底盘订阅 `/cmd_vel`（`geometry_msgs/msg/Twist`）。`linear.x` 单位 m/s，
`angular.z` 单位 rad/s。车体是差速履带；驱动会按轮距换算左右轮速度，底盘
固件的单轮上限为 ±500 mm/s（整车约 0.50 m/s）。

**先确认周围无人且急停可用。** 以下仅为低速、短时人工测试示例，不要与遥控器
或 Nav2 同时发布速度：

```bash
# 低速直行，10Hz 连续发；按 Ctrl+C 后看门狗在约 0.5 秒内停止目标速度
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.05}, angular: {z: 0.0}}"

# 明确发布零速度
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}"
```

默认 `cmd_timeout:=0.5` 秒。上位机不再发送 `/cmd_vel` 时看门狗撤销速度意图并
让底盘软停车；不要把它设为 `0`，因为 `0` 表示关闭看门狗。

键盘遥控使用工程脚本，它会按当前轮距计算转向角速度，避免直接使用键盘遥控
默认的过高线速度/不合适转速：

```bash
cd ~/ros2_ws
./teleop.sh
# 可覆盖线速度和原地转向单轮速度（mm/s）
LINEAR=0.15 WHEEL_TURN=100 ./teleop.sh
```

按键：`i` 前进、`,` 后退、`j/l` 左右转、`k` 停车、`u/o/m/.` 边走边转、
`q/z` 调线速度、`w/x` 调角速度、`Ctrl+C` 退出。人工遥控和 Nav2/其它速度源
不要同时发布；任务层启用后底盘只听 `cmd_vel_mux`，直接向 `/cmd_vel` 发速度
不会到达底盘。

### 急停与故障清除

```bash
# 锁存急停并清除当前速度指令
ros2 service call /chassis/estop std_srvs/srv/SetBool "{data: true}"

# 人工确认周围安全后清除急停锁存
ros2 service call /chassis/estop std_srvs/srv/SetBool "{data: false}"

# 请求清除底盘锁存故障；先排除故障根因
ros2 service call /chassis/clear_fault std_srvs/srv/Trigger "{}"
```

急停清除后不会自动起步，但下一个有效的 `/cmd_vel` 会重新使能。急停/故障状态
与底盘硬件行为应以现场实测为准；软件急停不能替代硬件急停。

查看底盘诊断：

```bash
ros2 topic echo /diagnostics
ros2 topic hz /odom
ros2 topic hz /imu
ros2 topic hz /gps/fix
```

`/diagnostics` 中检查 `link_alive`、`enabled`、`estop_latched`、`state`、
`fault_code`、`cmd_timeout_active` 和 `target_left_mmps/target_right_mmps`。
`cmd_timeout_active=True` 表示最近没有收到有效速度命令；`enabled=False` 或
`state=DISABLED` 时底盘不会按目标速度运动。速度诊断值在非 RUN 状态下可能冻结，
应同时看 `speed_trustworthy`。

硬件急停、底盘 `/chassis/estop` 锁存急停和任务层 `estop` 模式不是同一个接口：
任务层 `estop` 是仲裁器输出零速度，不能代替底盘锁存急停或实体急停按钮。

`/gps/fix` 在固件无定位时不发布；配置频率默认 1 Hz。

### 电池与电源监视

底盘固件用 PA4（ADC1_IN4）采样电池分压后电压，把电压和电量装进上行遥测帧
（`off 54 batt_mv` u16 / `off 56 batt_pct` u8），上位机侧解析后以 1 Hz 发布：

```bash
# 标准电池消息：voltage(V)、percentage(0~1)、present
ros2 topic echo /battery_state
ros2 topic echo /battery_state --field voltage
ros2 topic hz /battery_state

# 诊断里同时有原始值和换算值
ros2 topic echo /diagnostics | grep -A1 batt
```

`present=false` 表示固件还没采到有效电压（ADC 未就绪或采样失败，此时
`batt_mv=0`）。`percentage=NaN` 表示固件只给出电压、电量未知（`batt_pct=0xFF`）。
发布频率由 `battery_rate` 参数控制，默认 1 Hz。

电压阈值和分压比在固件 `SYSTEM/power/power_mon.h` 里，换电池必须同步修改，
否则电压正确但电量百分比没有意义：

| 宏 | 含义 | 当前默认 |
|---|---|---|
| `BATT_VDIV_RATIO` | 分压比 (R上+R下)/R下 | 12.4（稳压源定标值） |
| `BATT_EMPTY_MV` | 电量 0% 对应电压 | 10500 |
| `BATT_FULL_MV` | 电量 100% 对应电压 | 12600 |
| `BATT_LOW_MV` | 低压告警阈值，0 = 关闭 | 10800 |

当前电池为 3S 锂电（满电 12.6 V，空电 10.5 V），上面三个电压阈值即按此配置。
分压比必须用万用表实测校准，不能只按电阻标称值推算：

```
新分压比 = 旧分压比 × 万用表实测电池电压 ÷ 遥测报的电压
```

本项目用 12.60 V 稳压源定标：`11.7 × 12.60 ÷ 11.88 = 12.4`。**必须用稳压源**，
不要用电池 + 万用表现场凑：电池端电压随负载漂移 ±0.15 V，两仪不同步读会把
误差算进比值（实测三次分别算出 12.49 / 11.98 / 11.66，偏差达 7%）。
分压比 12.4 时 ADC 满量程对应 40.9 V；`batt_mv` 是 u16，上限 65.5 V，
分压比再大要重新核算溢出。

GPS 电源（PA15 GPSON_OFF）由固件 `Power_Init()` 固定使能，协议里没有开关
命令也不上报该引脚状态，因此无法从 ROS 侧判断 GPS 是否供电。需要确认 GPS 是否
工作，看 `/gps/fix` 是否有数据或 `/diagnostics` 里的 `gps_sat`；需要直接看电源
使能位，用固件调试串口的 `PWR` 行（`PWR batt:... low:0 gps_pwr:1`）。

## 3. 建图与地图保存

> **车上先停整机栈**：`cerberus-stack.service` 开机常驻，占着雷达串口
> （`/dev/cerberus_lidar`）和 `odom->base_footprint` TF。命令行建图前必须先
> `sudo systemctl stop cerberus-stack`，建完 `sudo systemctl start cerberus-stack`
> 恢复；雷达会被两个进程同时打开。网页"开始建图"按钮会自动做这套互斥
> （见 3.1），推荐优先用网页。

默认用 SLAM Toolbox 建图（`cartographer_ros` 本机未安装）：

```bash
ros2 launch cerberus_mapping mapping.launch.py rviz:=true
```

若要显式指定后端：

```bash
ros2 launch cerberus_mapping mapping.launch.py \
  backend:=slam_toolbox rviz:=true
```

常用建图参数：

| 参数 | 默认值 | 用途 |
|---|---|---|
| `backend` | `slam_toolbox` | `slam_toolbox` 或 `cartographer`（需已安装 cartographer_ros） |
| `use_ekf` | `true` | 融合轮速和 IMU；关闭时底盘发布里程计 TF |
| `use_task` | `false` | 启动任务层 `mode_manager`；网页「人工接管」建图需 `true`（底盘改订 `cmd_vel_mux`） |
| `task_mode` | `idle` | 任务层初始模式；网页遥控建图用 `teleop` |
| `rviz` | `false` | 启动建图 RViz |
| `stagger` | `true` | 分步启动 |
| `slam_only` | `false` | 只启动 SLAM，复用外部已启动的传感器 |
| `chassis_delay` / `lidar_delay` | `6` / `12` 秒 | 底盘/雷达启动延时 |
| `ekf_delay` / `slam_delay` | `18` / `24` 秒 | EKF/SLAM 启动延时 |
| `task_delay` | `20` 秒 | 任务层启动延时（晚于底盘、早于 SLAM） |
| `use_nav` | `false` | 额外拉起 Nav2（在线 SLAM 模式：`map:=''`，`map->odom` 由 slam 发） |
| `explore` | `false` | 自主探索建图；隐含 `use_task:=true`、`task_mode:=waypoint`、`use_nav:=true` |
| `nav_delay` / `explore_delay` | `30` / `44` 秒 | Nav2 / 探索节点启动延时，必须晚于 SLAM、晚于 Nav2 active |
| `with_monitor` | `true` | 启动 MQTT 监控链路（`monitor_node` + `remote_bridge`）；**网页遥控靠它** |
| `with_bridge` | `true` | 启动 `remote_bridge`（命令下行）；关掉只剩遥测上行，收不到遥控 |
| `web_video` | `true` | 启动 `web_video_server`（面板视频源，端口 8090） |
| `monitor_delay` | `26` 秒 | 监控链路启动延时，晚于底盘与任务层 |
| `rviz_delay` | `30` 秒 | RViz 启动延时 |
| `fixed_resolution` / `stamp_mode` | 自动配对 | 高级雷达覆盖项；通常不要手动改，须与 `backend` 匹配 |

建图时网页「人工接管」的完整链路（少一环车就不动）：

```
网页 /api/teleop -> MQTT teleop.cmd -> remote_bridge -> /cmd_vel_teleop
  -> mode_manager(teleop) -> /cmd_vel_mux -> chassis_driver
```

因此 `use_task:=true`（底盘改订 `cmd_vel_mux`）、`task_mode:=teleop`、
`with_bridge:=true` 三者缺一不可。

SLAM Toolbox 建图时，可用工作区中的脚本同步保存栅格地图和 posegraph：

```bash
cd ~/ros2_ws
./save_map.sh room_1030
# 或自动使用时间戳名称
./save_map.sh
```

脚本要求 SLAM Toolbox 建图正在运行。posegraph 用于 SLAM Toolbox 定位；
生成的 `.yaml`/`.pgm` 用于 AMCL 或 Nav2 静态地图。不要把 Cartographer 的
`.pbstream` 当作 SLAM Toolbox posegraph。

有 `/map` 栅格图但只需要保存 Nav2/AMCL 使用的 YAML/PGM 时：

```bash
ros2 run nav2_map_server map_saver_cli \
  -f "$HOME/ros2_ws/src/cerberus_mapping/maps/room_saved"
```

此命令只保存栅格地图，不会生成 SLAM Toolbox 的 `.posegraph/.data`。

### 3.1 用网页控制台建图（无需命令行）

控制台（`TOOLS/web/panel.py`）多了一张「建图 / 地图」卡片，把建图全生命周期
搬到网页：起停建图、实时 `/map` 预览（叠加车位姿）、保存/列出/删除地图、
以及「系统总览」列出全部节点/话题/服务与传感器频率。

它依赖一个只在车上跑的本机探针 `cerberus_probe_cpp` 的 `ros_probe_cpp`（监听 127.0.0.1:8095，
由 `cerberus-probe.service` 开机自启）。浏览器
只访问 panel，panel 经 `/probe/*` 反代到探针，所以探针不暴露到局域网。**建图与
整机栈互斥**：点"开始建图"会先 `systemctl stop cerberus-stack` 释放雷达与 TF，
点"停止建图"后自动恢复整机栈（可在卡片上取消勾选"建图后恢复整机栈"）。

> **安全约定（2026-11-27 事故后加固）**：`POST /mapping/stop` 的 `restore_stack`
> **缺省为 false**，必须显式发 `{"restore_stack": true}` 才会拉起整机栈。
> 恢复整机栈等于让车重新上电运动，不能由缺省值触发。同时开机默认
> `task_mode:=idle`（原来的 `follow` 会在恢复后立刻去找人），
> 要跟随请手动切模式。

```bash
# 起整机栈（含探针启动依赖），浏览器开 http://<车IP>:8080
bash TOOLS/stack/start_stack.sh
```

网页「开始建图」等价于在车上执行（`use_task` 打开时遥控才会落到车）：

```bash
ros2 launch cerberus_mapping mapping.launch.py \
  backend:=slam_toolbox use_task:=true task_mode:=teleop
```

要点：
* 建图遥控链路：网页方向键 -> `remote_bridge` -> `cmd_vel_teleop` ->
  `mode_manager` -> `cmd_vel_mux` -> 底盘。所以建图必须 `use_task:=true`，
  且底盘 `cmd_vel` 由 `mapping.launch.py` 自动 remap 到 `cmd_vel_mux`。
* 「保存」调 `save_map.py`，同时写 `.pgm/.yaml` 与 `.posegraph/.data`；
  只有 slam_toolbox 后端能存位姿图，cartographer 只能存栅格图。
* 加载某张地图做定位仍在启动时选：
  `ros2 launch cerberus_bringup_cpp bringup.launch.py slam_map:=.../maps/<name>`。
* 探针只读模式（禁起停/保存/删除）：`ros2 run cerberus_probe_cpp ros_probe_cpp --read-only`。

### 3.2 自主建图（frontier 探索）

不用人遥控，车自己找"已探索/未探索的交界"并逐个走过去，探完原地停车，
等你在网页点「保存」。只发 Nav2 目标，不直接发 `cmd_vel`。

```bash
sudo systemctl stop cerberus-stack          # 命令行方式必须自己先停整机栈
ros2 launch cerberus_mapping mapping.launch.py \
  backend:=slam_toolbox explore:=true
```

网页方式：勾选「自主探索」再点「开始建图」——探针会自动停/恢复整机栈，
并且只允许 `slam_toolbox`（`cartographer_ros` 未安装，且探索要用 slam 的
`/map` 喂 Nav2 的全局代价地图）。

启动顺序是 底盘 6s -> 雷达 12s -> EKF 18s -> 任务层(waypoint) 20s ->
SLAM 24s -> Nav2 30s(内部再错峰 8s) -> 探索节点 44s。Nav2 的
`global_costmap` 在 activate 时无限等 `map` 坐标系，所以 `nav_delay` 不能早于
`slam_delay`。

看进度：

```bash
ros2 topic echo /cerberus/explore/state          # JSON：state/clusters/goal/blacklist
tail -f /tmp/cerberus_mapping.log                # 建图整组（含探索节点）的输出
curl -s http://127.0.0.1:8095/status | jq .explore
```

`state` 含义：`wait_map` 等地图/边界、`exploring` 正在探索、
`goal_sent` Nav2 正在去目标、`finished` 探索完成（请保存地图）。
算法来自上游 `frontier_exploration_ros2`，参数在
`src/cerberus_explore_cpp/config/explore_params.yaml`，改完重启建图即可
（`--symlink-install` 下不用重编）。

车不动或原地打转时按顺序查：

1. `ros2 topic echo /cerberus/mode/state` 必须是 `waypoint`；否则
   `ros2 service call /cerberus/mode/set_mode cerberus_msgs/srv/SetMode "{mode: waypoint}"`。
2. `ros2 action list | grep navigate_to_pose` 有输出才说明 Nav2 起来了。
3. `/map` 在涨（`ros2 topic hz /map` 约 1 Hz），`state` 不是 `stale_map`。
4. `/cerberus/explore/state` 长时间停在同一个 `clusters` 且车不动 = 老在同一个
   地方失败（门坎/玻璃/太窄/被家具挡）：上游用 frontier suppression 冷却后
   换目标，可调 `explore_params.yaml` 里的 `frontier_suppression_*` 或换场地。
5. 目标发得出来但车不动：看 `cmd_vel_mux` 有没有速度
   （`ros2 topic hz /cmd_vel_mux`），没有就是 Nav2 规划失败或控制器被卡。
   上游节点日志在 `/tmp/cerberus_mapping.log`（或建图终端），可看到
   `Sending frontier goal` / `No more frontiers found`。

## 4. Nav2 导航命令

### 查看导航动作与状态

```bash
ros2 action list
ros2 action info /navigate_to_pose
ros2 action info /navigate_through_poses
ros2 action info /follow_waypoints
ros2 topic echo /map --once
ros2 topic echo /odometry/filtered --once
```

### 导航前检查（尤其是实车）

确认定位、雷达、TF 和局部代价地图都在更新，再发送目标：

```bash
# 看全局地图尺寸和发布者；slam_toolbox 定位时完整地图应由 map_server 发布
ros2 topic info --verbose /map
ros2 topic echo /map --once

# X4 雷达通常约 8 Hz；里程计约 50 Hz
ros2 topic hz /scan
ros2 topic hz /odom

# 局部 costmap 内部更新配置为 5 Hz，对外发布配置为 2 Hz
ros2 topic hz /local_costmap/costmap
ros2 topic hz /local_costmap/costmap_updates
ros2 lifecycle get /local_costmap/local_costmap

# 检查传感器到机器人、定位到里程计的 TF
ros2 run tf2_ros tf2_echo base_footprint laser_frame
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo map odom

# 看底盘是否使能、急停/故障和速度看门狗状态
ros2 topic echo /diagnostics
```

RViz 的 `Map` 显示 `/map` 全局静态地图；局部代价地图只显示车附近的滚动窗口，
这是正常的。SLAM Toolbox 自己的局部栅格话题是 `/slam_toolbox/map`，不是全局图。
如果日志持续刷
`The /scan observation buffer has not been updated`，或局部 costmap 不更新，
即使 `/scan` 有发布者也不要继续导航：先确认扫描有持续消息、TF 可查、costmap
生命周期为 `active`，再检查 CPU/节点日志。不要靠关闭告警或调大传感器超时
掩盖问题；该告警表示局部避障数据过期。

### 发一个地图坐标目标

先确认机器人已定位、`/map` 是预期的全局地图、RViz 坐标系为 `map`。再发送
一个目标（以下 `x`、`y` 是地图坐标，yaw 目前为 0）：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.5, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}" \
  --feedback
```

也可以用 RViz 的 “2D Goal Pose” 发目标。不要在定位/地图未确认时向真实机器人
发送目标。室外的经纬度目标不能直接填进这个 `map` 坐标目标。

### 连续经过多个目标点

`/navigate_to_pose` 每次只接受一个目标。正在导航时再向它发送新目标，会抢占/
替换当前目标，不会自动排队。因此，连续下发两个单点目标可能取消第一个；要
按顺序经过多个点，应一次调用 `/navigate_through_poses`：

```bash
ros2 action send_goal /navigate_through_poses \
  nav2_msgs/action/NavigateThroughPoses \
  "{poses: [
    {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.5, z: 0.0}, orientation: {w: 1.0}}},
    {header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0, z: 0.0}, orientation: {w: 1.0}}}
  ]}" --feedback
```

`/navigate_through_poses` 用一条连续路径依次经过多个目标，不保证在每个点都
停下。`/follow_waypoints` 会按点调用导航；当前参数配置为每个航点暂停 200 ms，
单个点失败时继续处理后续点（`stop_on_failure: false`）。查看动作服务端：

```bash
ros2 action info /navigate_through_poses
ros2 action info /follow_waypoints
```

若再次向 `/navigate_to_pose` 发送目标，会抢占当前目标，不会排队。发多个目标
时一次调用 `/navigate_through_poses` 或 `/follow_waypoints`；若通过网页/MQTT
发送，当前没有转换层会把业务命令自动提交给这些 Nav2 动作。

直接启动 Nav2 的入口为：

```bash
# 只启动导航；依赖已有 SLAM 提供 map->odom
ros2 launch cerberus_navigation navigation.launch.py

# 加载静态地图时启动 map_server + AMCL
ros2 launch cerberus_navigation navigation.launch.py \
  map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1029.yaml

# 单独启动轮速+IMU EKF（同时需启动 description 和底盘）
ros2 launch cerberus_navigation ekf.launch.py
```

### 可选任务层（默认关闭）

`cerberus_task_cpp` 包已在当前工作区中。它负责速度仲裁和模式管理；默认不随整机
启动。开启后底盘订阅 `/cmd_vel_mux`，Nav2/跟随节点的速度须经仲裁器转发，
不要绕过仲裁器直接给底盘发 `/cmd_vel`。

默认 follow 使用 Nav2 对人员目标做路径规划，因此需要有效的地图和定位。
`task_mode:=follow` 时 bringup 默认强制启用 Nav2、相机、视觉检测和语义障碍投影；
相机配准点云默认关闭，语义投影直接使用深度图。定位地图/posegraph 无效时 Nav2
可能无法正常启动，跟随状态会显示等待 Nav2 或定位 TF，车辆应保持停止。Nav2
局部代价地图融合 `/scan` 与 `/semantic_obstacles`；语义障碍是补充，不替代激光和
实体急停。

```bash
# 跟随避障：需要有效地图/定位，默认启动链路已包含 Nav2 和语义障碍感知
# use_task 会让底盘改订阅 cmd_vel_mux；task_delay 默认在 Nav2 后启动任务层
ros2 launch cerberus_bringup_cpp bringup.launch.py \
  use_task:=true task_mode:=follow

# 选择与 posegraph 配套的 SLAM 地图前缀（前缀不带扩展名）
ros2 launch cerberus_bringup_cpp bringup.launch.py \
  slam_map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1029 \
  use_task:=true task_mode:=follow

# 与整机同时启动但先处于 idle（安全静止）。idle 不限定需要哪个子系统，
# 所以默认仍按完整导航链路启动
ros2 launch cerberus_bringup_cpp bringup.launch.py \
  slam_map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1029 \
  use_task:=true task_mode:=idle rviz:=true

# 也可单独启动跟随任务层；完整依赖（含定位、Nav2、视觉和雷达）须先就绪
ros2 launch cerberus_task_cpp task.launch.py mode:=follow
```

上面的整机命令会启动底盘、雷达、深度相机、视觉检测、定位、Nav2 和任务层。
先停止其它正在运行的 bringup/相机/底盘 launch，
避免重复占用相机或设备。首次实车测试须有人看护、在空旷区域进行，并确保实体
急停可用。

`cerberus_task_cpp task.launch.py` **只启动任务层**（`mode_manager` 和当前初始模式
对应的节点），不会启动底盘、雷达、相机、视觉或 Nav2。单独启动时，须先由其它
launch 确认这些输入设备/节点已经运行；底盘驱动还必须订阅仲裁器出口：

```bash
ros2 launch cerberus_chassis_cpp chassis_driver.launch.py \
  cmd_vel_topic:=cmd_vel_mux
ros2 launch cerberus_task_cpp task.launch.py mode:=follow
```

上面两条命令**不包含**雷达、相机和视觉启动命令；这些仍须由已有传感器/
bringup launch 启动。不要同时运行整机 bringup 和独立底盘/相机 launch。
独立启动时，任务层上电进入 `follow` 不会自动调用视觉联动服务；若视觉此前被
关闭，按第 5 节调用 `/cerberus/vision/set_vision` 明确启用并将类别设为
`person`。整机 bringup 默认会启动视觉。
直接 `ros2 run cerberus_follow_cpp follow_person` 也不是完整启动方式：没有
`mode_manager` 时节点收不到跟随模式状态，也不会提交跟随导航目标。

启动后检查安装、节点和接口：

```bash
ros2 pkg prefix cerberus_task_cpp
ros2 pkg executables cerberus_task_cpp
ros2 node list
ros2 service list | grep -E '^/cerberus/(mode|vision)/'
ros2 topic list | grep -E '^/(cerberus|camera|scan|cmd_vel)'
```

跟随所需的输入和输出可逐项检查（每条命令在单独终端运行，`hz` 会持续统计，
按 `Ctrl+C` 结束）：

```bash
ros2 topic echo /cerberus/mode/state
ros2 topic echo /camera/color/camera_info --once
ros2 topic echo /cerberus/detections --once
ros2 topic hz /scan
ros2 topic hz /camera/depth/image_raw
ros2 topic echo /cerberus/task/status
ros2 action list | grep navigate_to_pose
ros2 topic info --verbose /cmd_vel
ros2 topic info --verbose /cmd_vel_mux
```

`/cerberus/mode/state` 必须是 `follow`；检测结果里要有 `class_name: person` 且
置信度不低于默认 `0.45`。跟随视觉白名单默认还包含 `chair`、`bicycle`、`car`，
供语义障碍投影使用；只有 `person` 会作为跟随目标。状态中 `waiting_nav2`、
`no_localization`、`no_scan`、
`no_tf` 可分别帮助定位 Nav2 action、定位 TF、雷达或相机 TF 的问题。
默认 Nav2 跟随速度链路为：Nav2 平滑速度 `/cmd_vel` -> 跟随节点按人距限幅后的
`/cmd_vel_follow` -> 模式仲裁器 `/cmd_vel_mux` -> 底盘。若车不动，检查这三个话题
的发布/订阅者、定位与 costmap 状态、底盘急停/故障，以及 chassis_driver 是否订阅
`cmd_vel_mux`。

#### 不依赖地图的局部跟随

空旷、无需绕行全局障碍的场景可改用局部跟随：跟随节点根据相机深度/检测和前向
雷达直接产生受限速度，不提交 Nav2 目标，因此无需地图、定位或 Nav2。它不能像
Nav2 那样规划绕过障碍；障碍检查和停车只是补充保护，不能替代现场看护或实体急停。

先将 `src/cerberus_task_cpp/config/task_params.yaml` 中
`follow_person.ros__parameters.use_nav2` 改为 `false`，然后重建并重新加载工作区：

```bash
cd ~/ros2_ws
colcon build --packages-select cerberus_task_cpp
source install/setup.bash
```

停止旧 launch 后，用以下参数启动；相机、雷达、视觉仍须正常工作：

```bash
ros2 launch cerberus_bringup_cpp bringup.launch.py \
  use_task:=true task_mode:=follow follow_force_nav2:=false
```

局部跟随仍通过 `cmd_vel_follow`、`cmd_vel_mux` 到达底盘。改回 Nav2 跟随时，将
`use_nav2` 恢复为 `true` 并重建；启动时不要关闭 `use_navigation` 或
`follow_force_nav2`。

运行中切模式和查询模式：

```bash
# SetMode 请求字段为 mode、vision_enabled、enable_classes。
# vision_enabled 当前由 mode_manager 忽略；视觉开关由模式和 auto_vision 控制。
ros2 service call /cerberus/mode/set_mode cerberus_msgs/srv/SetMode \
  "{mode: follow, vision_enabled: true, enable_classes: []}"
ros2 service call /cerberus/mode/set_mode cerberus_msgs/srv/SetMode \
  "{mode: idle, vision_enabled: false, enable_classes: []}"
ros2 service call /cerberus/mode/set_mode cerberus_msgs/srv/SetMode \
  "{mode: estop, vision_enabled: false, enable_classes: []}"
ros2 service call /cerberus/mode/get_mode std_srvs/srv/Trigger "{}"
ros2 topic echo /cerberus/mode/state
ros2 topic echo /cerberus/task/status
```

`SetMode` 返回 `success: true` 只表示请求模式有效并已接受，不代表跟随输入和底盘
速度链路正常。省略 `enable_classes` 或传空数组时，follow 默认启用 `person`、
`chair`、`bicycle`、`car`；只有 `person` 是跟随目标。传非空数组可覆盖当前模式的类别白名单，例如
`enable_classes: ['person']`。当前实现不会根据请求里的 `vision_enabled` 开关视觉。
自动联动由 `mode_manager` 的 `auto_vision` 参数决定，idle/estop 时是否关闭由
`vision_off_when_idle` 决定。

`follow` 会用视觉检测/深度信息生成 map 系目标，由 Nav2 根据激光与语义代价地图
规划绕障；跟随节点还会在前向雷达过近或雷达超时时取消导航目标。该软件链路
不是安全认证的防撞系统，也不覆盖所有侧方/后方风险；实车测试须有人看护、
在空旷区域低速进行并确保实体急停可用。
`waypoint` 只切换到 Nav2 的速度源，不会自动创建路线或下发位置目标；
还需按上面的 Nav2 动作命令发送导航目标。`idle` 是任务层软停，不等价于底盘
锁存急停。任务层支持模式：`idle`、`follow`、`waypoint`、`estop`。
当前启动文件只启动初始模式对应的模式节点：若以 `idle` 启动后再切换到
`follow`，不会自动创建跟随节点；要使用跟随，请在启动时设置
`task_mode:=follow`（单独启动时用 `mode:=follow`）。

以 `task_mode:=follow` 启动时 Nav2 已启动，但切到 `waypoint` 不会自动
创建路线或目标；`mode_manager`
会在切换时告警指出“源上没有发布者”。要导航到点请另行下发 Nav2 目标。

#### 任务层参数

完整默认值见 `src/cerberus_task_cpp/config/task_params.yaml`；运行中的值可查看：

```bash
ros2 param dump /mode_manager
ros2 param dump /follow_person
ros2 param get /follow_person follow_distance
```

常用跟随参数包括 `follow_distance`（期望距离，米）、`min_confidence`（目标置信
度下限）、`use_depth`（是否优先使用深度图）、`camera_height`（相机离地高度，
需与安装标定一致）、`distance_scale`（单目地面测距校准）、
`goal_update_distance` / `goal_update_interval`（动态目标更新阈值/频率）以及
`safety_stop`（雷达前向取消目标距离）。运动速度上限由 Nav2 controller 参数控制。

雷达判障有两道过滤，避免车载附件把车锁死：

- `safety_body_half_length` / `safety_body_half_width`（默认 0.200 / 0.105，
  取自 URDF 的 `body_length/2`、`body_width/2）：激光读数落在车体轮廓内时
  只可能是车载附件（相机排线就悬在雷达上方），一律丢弃。设 0 关闭。
- `safety_min_points`（默认 3）/ `safety_near_margin`（默认 0.10 米）：
  扇区内至少有这么多条 beam 落在 `safety_stop + safety_near_margin` 内才算
  真障碍；更少的零星近点（反光、水雾、误码）降级为警告，不触发硬停。
  `safety_min_points: 1` 关闭这层过滤。

改这两个参数前请确认车体尺寸与 URDF 一致；它们只过滤“物理上不可能”的读数
和零星噪点，真实的多 beam 障碍仍然会停车。调整前
应先确保参数单位和实际安装匹配；不要为了让车“动起来”而降低安全限制。

注意：`follow_person` 和 `mode_manager` 在启动时读取参数并缓存到节点成员变量，
没有动态参数回调。对它们执行 `ros2 param set` 只会改 ROS 参数服务器里的值，
**不会更新当前控制行为**。请修改任务参数 YAML 后重启任务节点；若使用安装版
默认参数，重建并重新 source 工作区：

```bash
cd ~/ros2_ws
colcon build --packages-select cerberus_task_cpp
source install/setup.bash
```

然后停止并重新启动 bringup/任务 launch。若只修改 `/cerberus_vision_cpp` 的运行时
视觉设置，可使用上一节所列的视觉参数或 `/cerberus/vision/set_vision` 服务；
不要把视觉节点的动态参数接口当作任务层参数的动态调参接口。

### 底盘链路端到端检查

底盘链路已于 2026-11-19 实测标定完成（编码器极性修正、轮径 54 mm、
odom 误差 <3%）。**换 car_v3 后必须重标**：驱动齿盘分度圆 R=50.23 mm
（直径 100.46 mm，不是外径 92.46 mm），`track_mm=324`；若固件仍按旧轮径 54 mm
换算，里程计速度会偏小约 46%，指令实速会放大约 1.86 倍。日常检查直接用
`/diagnostics`、`/cmd_vel` 与 `/odom`：

```bash
# 前进时 speed_left/right 应为正且接近 target_*_mmps
ros2 topic pub -r 10 -p 50 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.1}, angular: {z: 0.0}}"
ros2 topic echo /diagnostics --field status
# 里程计：重启底盘归零后直行，Δx 与卷尺差 <3%
ros2 topic echo /odom --field pose.pose.position.x --once
```

旧的 `verify_ros_chain.sh`（依赖缺失的 `chassis_ros_check.py`）已归档到
`TOOLS/_archive/`。

## 5. 相机、视觉和语义障碍

整套深度相机 + 检测 + 语义投影：

```bash
ros2 launch cerberus_vision_cpp depth_semantic.launch.py
```

单独启动视觉节点（默认订阅相机彩色图）：

```bash
ros2 launch cerberus_vision_cpp vision.launch.py
```

主要启动参数：

| 启动文件 | 参数 | 默认值 | 用途 |
|---|---|---:|---|
| `depth_semantic.launch.py` | `start_camera` / `start_vision` / `start_projection` | `true` | 分别启动相机、检测、投影 |
| 同上 | `color_fps` / `depth_fps` | `30` / `30` | 相机帧率；只支持 640x480@30 |
| 同上 | `publish_mount_tf` | `true` | 独立启动时补相机静态 TF；bringup 下设 `false` |
| 同上 | `camera_x/y/z` | `0.176/0.0/0.140` | 相机安装平移，米（y=0 为左右中线） |
| 同上 | `camera_roll/pitch/yaw` | `0/0/0` | 相机安装旋转，弧度 |
| `vision.launch.py` | `model_path` | 包内 `yolov5s.om` | 模型文件路径 |
| 同上 | `params_file` | 包内参数 YAML | 视觉参数文件 |
| 同上 | `input_topic` | `/camera/color/image_raw` | ROS 图像输入 |
| 同上 | `start_camera` | `false` | 视觉节点直接打开 V4L2；勿与 Astra 抢同一设备 |
| 同上 | `infer_interval` / `infer_streams` | `2` / `1` | 每 N 帧推理/模型流数 |
| 同上 | `confidence_threshold` | `0.5` | 置信度阈值 |
| 同上 | `perf_log` | `false` | 打印分阶段性能日志 |

运行时调视觉（不需重启）：

```bash
ros2 param set /cerberus_vision_cpp vision_enabled false
ros2 param set /cerberus_vision_cpp vision_enabled true
ros2 param set /cerberus_vision_cpp confidence_threshold 0.35
ros2 param set /cerberus_vision_cpp infer_interval 3
ros2 param set /cerberus_vision_cpp enable_classes "['person']"
```

也可通过服务同时修改多项。数值哨兵值表示“不修改”；`set_classes: true` 时，
空 `enable_classes` 表示允许全部类别：

```bash
ros2 service call /cerberus/vision/set_vision cerberus_msgs/srv/SetVision \
  "{enabled: true, confidence_threshold: 0.4, infer_interval: 2, set_classes: true, enable_classes: ['person', 'bicycle']}"

ros2 service call /cerberus/vision/set_vision cerberus_msgs/srv/SetVision \
  "{enabled: false, confidence_threshold: 0.0, infer_interval: 0, set_classes: false, enable_classes: []}"
```

查看视觉输出：

```bash
ros2 topic echo /cerberus/detections --once
ros2 topic echo /semantic_obstacles --once
```

## 6. MQTT 远程监控与任务命令

启动 MQTT 桥（默认配置见 `src/cerberus_monitor_cpp/config/monitor_params.yaml`）：

```bash
ros2 launch cerberus_monitor_cpp monitor.launch.py
ros2 launch cerberus_monitor_cpp monitor.launch.py \
  broker_host:=192.168.1.10 device_id:=cerberus_02 mqtt_client_id:=c02
```

MQTT 参数还可通过 launch 参数覆盖：`broker_host`、`broker_port`、`keepalive`、
`qos`、`username`、`password`、`device_id`、`mqtt_client_id`、
`mqtt_topic_prefix`、`position_interval`、`task_status_topic`、`odom_topic`、
`task_command_topic`、`params_file`。

当前默认 broker 为 `100.103.205.8:1883`，设备标识为 `cerberus_01`，用户名和
密码为空（匿名连接），位姿每 2 秒上报一次。部署到其他网络或 broker 时应通过
launch 参数或独立参数文件覆盖；不要把真实凭据提交到仓库。

默认 MQTT 主题：

| 方向 | 主题 | 内容 |
|---|---|---|
| ROS -> MQTT | `cerberus/<device_id>/position` | 周期上报 `/odom` 的位置和四元数；是 odom 局部坐标 |
| ROS -> MQTT | `cerberus/<device_id>/task_status` | 上报任务状态话题的任务编号、状态、进度和说明 |
| ROS -> MQTT | `cerberus/<device_id>/telemetry` | 周期健康度 + 电池 + 底盘状态，见下表 |
| ROS -> MQTT | `cerberus/<device_id>/ack` | 每条下行命令的受理结果（来自 `remote_bridge`） |
| ROS -> MQTT | `cerberus/<device_id>/event` | 导航/模式/急停的执行结果与状态迁移 |
| MQTT -> ROS | `cerberus/<device_id>/command` | JSON 转成 `cerberus_msgs/msg/TaskCommand` 并发布到 `task_command` |

### 上行数据在哪里看

上行数据只发到 broker，**不进 ROS 话题**，所以 `ros2 topic echo` 看不到。
用 MQTT 客户端直接订阅：

```bash
# 看全部上行（-v 会打印主题名）
mosquitto_sub -h 100.103.205.8 -t 'cerberus/cerberus_01/#' -v

# 只看遥测，取一帧后退出
mosquitto_sub -h 100.103.205.8 -t 'cerberus/cerberus_01/telemetry' -C 1 | python3 -m json.tool

# 多台设备一起看
mosquitto_sub -h 100.103.205.8 -t 'cerberus/+/telemetry' -v
```

`telemetry` 周期由 `telemetry_interval` 控制（默认 2 s，约 21 MB/天；纯省流量可改回 10~30 s）：

```bash
ros2 launch cerberus_monitor_cpp monitor.launch.py with_bridge:=true
timeout 40 mosquitto_sub -h 100.103.205.8 -t 'cerberus/+/telemetry' -v
```

`telemetry` 中包含电池与底盘状态（来自 `/diagnostics`）：

```json
{
  "device_id": "cerberus_01",
  "mode": "idle",
  "estop": false,
  "teleop": false,
  "power": {"batt_mv": 11210, "batt_v": 11.21, "batt_pct": 34},
  "chassis": {
    "state": "RUN", "flags": "LINK_OK,MOTION_EN", "fault_code": "NONE",
    "link_alive": true, "us_age_ms": 40, "imu_age_ms": 30,
    "gps_fix": 1, "gps_sat": 9,
    "speed_left_mmps": 0, "speed_right_mmps": 0,
    "level": 0, "message": "ok"
  },
  "net": {"iface": "ppp0", "ip": "10.1.2.3", "cellular": true},
  "cpu": {"load1": 0.8, "temp_c": 52.0},
  "mem": {"total_mb": 3800, "used_pct": 41.2},
  "disk_used_pct": 63.5
}
```

`power` / `chassis` 为 `null` 表示还没收到过诊断帧（底盘驱动没起，或
`diagnostics_topic` 不匹配）。`batt_pct` 为 `null` 表示固件报电量未知。

下行 JSON 字段为 `task_id`、`command_type`、`target_location`、`order_id`、
`payload`，例如：

```json
{
  "task_id": "test-001",
  "command_type": "goto",
  "target_location": "room-a",
  "order_id": "",
  "payload": ""
}
```

> **下行有两层，别弄混。** `monitor_node` 只把 JSON 转成
> `cerberus_msgs/msg/TaskCommand` 发到 `/task_command`，**不会驱动车**；真正能控车的是
> `remote_bridge`（`with_bridge:=true`）：它解析信封里的 `command_type`，直接调
> `mode_manager` 服务、Nav2 action、底盘急停服务。所以带完整命令信封
> （`msg_id`/`ttl_ms`/`priority`/`command_type`/`payload`）的报文会被两个节点同时
> 收到——`remote_bridge` 执行，`monitor_node` 另行转发。命令清单见
> `src/cerberus_monitor_cpp/README.md`。

### 网页遥控（人工接管）的状态确认

网页方向键（WASD）走的是 MQTT 命令链路，不是直连底盘。一条速度要落到底盘，
必须整条链都在：

```
浏览器按键 -> panel.py /api/command(teleop.enable) -> MQTT command
  -> remote_bridge 收到并回 ack(ACCEPTED) -> activate_mode(teleop)
  -> mode_manager 把 cmd_vel_teleop 转发到 cmd_vel_mux -> 底盘
```

**判"接管是否真的生效"只能看车端 ack，不能看 HTTP 200。** panel 的
`/api/command` 返回 200 只代表消息发进了 broker；`remote_bridge` 是否收到、
是否接受，要按信封里的 `msg_id` 去 `ack` 主题查回执。前端已按此实现：

- `teleop.enable` 发出后等对应 `msg_id` 的 ack（最多 1.5 s）。
- 收到 `ACCEPTED` → 显示"接管中"；被拒 → 显示车端给的原因；
  无回执 → 提示"车端无响应：remote_bridge 未运行？检查整机栈是否已启动"。
- 车端主动结束接管（看门狗超时、或他处发了 `teleop.disable`）会发
  `event: teleop_stopped`，前端收到立即清状态，不再"假接管中"。

命令行核对整条链：

```bash
# 1) 桥在不在、订没订上命令主题
ros2 node list | grep remote_bridge
# 2) 直接测切模式服务通不通（网页 enable 内部就是调它）
ros2 service call /cerberus/mode/set_mode cerberus_msgs/srv/SetMode "{mode: teleop}"
# 3) 看接管速度有没有进仲裁器、有没有被转发到底盘
ros2 topic echo /cmd_vel_teleop     # 应见网页发的 vx/wz
ros2 topic echo /cmd_vel_mux        # teleop 模式下应等于上面的值
ros2 topic echo /cerberus/mode/state  # 应为 teleop
```

几个容易踩的点：

- **`teleop_timeout`（默认 0.5 s）看门狗**：按住键时前端 10 Hz 发 `teleop.cmd`；
  只要 0.5 s 内没收到（切标签页、断网、4G 抖动），车端自动停车并结束接管。
  所以"按住不动却自己停了"多半是网络卡顿，不是 bug。
- **`teleop_mode: teleop` 必须配**：`teleop.enable` 时桥会自动 `activate_mode`
  切到 teleop。若留空，mode_manager 在别的模式（如 follow/waypoint）会一直
  发自己的速度，人工接管被盖掉。见 `monitor_params.yaml` 注释。
- **接管上限只能收紧**：`teleop_max_v`(0.30 m/s) / `teleop_max_w`(0.80 rad/s)
  是硬上限，远程 payload 里的 `max_v/max_w` 只能调小不能调大。
- **`NEED_ENABLE` 已限流**：接管失效后，桥对 `teleop.cmd` 的拒绝回执限到
  1 s 一次（按住键 10~20 Hz 不会刷屏）。
- 松开按键一定发 `(0,0)`：前端 `tele()` 合并发送，同一时刻最多一个请求在飞，
  且松手的 0 速度总是最新值，不会被攒着的旧帧挤掉。

## 7. 常用话题与服务速查

| 名称 | 类型 | 用途 |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 默认底盘速度输入；Nav2 平滑速度输出 |
| `/cmd_vel_follow` | `geometry_msgs/msg/Twist` | follow 节点按目标距离限幅后的速度源 |
| `/cmd_vel_mux` | `geometry_msgs/msg/Twist` | 启用 `cerberus_task_cpp` 后仲裁器到达底盘的唯一速度输入 |
| `/odom` | `nav_msgs/msg/Odometry` | 底盘里程计 |
| `/imu` | `sensor_msgs/msg/Imu` | IMU 数据 |
| `/gps/fix` | `sensor_msgs/msg/NavSatFix` | 原始 GPS；无 fix 时不发布 |
| `/battery_state` | `sensor_msgs/msg/BatteryState` | 电池电压/电量，默认 1 Hz；`present=false` 表示采样未就绪 |
| `/ultrasonic/left`、`/ultrasonic/center`、`/ultrasonic/right` | `sensor_msgs/msg/Range` | 超声数据 |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 底盘链路、故障、GPS fix/卫星数、电池 `batt_mv/batt_v/batt_pct` 等 |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF 融合里程计 |
| `/map` | `nav_msgs/msg/OccupancyGrid` | 静态地图或 SLAM 地图，依当前启动模式而定 |
| `/slam_toolbox/map` | `nav_msgs/msg/OccupancyGrid` | SLAM Toolbox 局部栅格图；有全局静态图时用于观察 |
| `/scan` | `sensor_msgs/msg/LaserScan` | 雷达扫描 |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | AMCL/SLAM Toolbox 初始位姿输入 |
| `/local_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | Nav2 局部代价地图 |
| `/cerberus/detections` | `cerberus_msgs/msg/DetectionArray` | YOLO 检测（无 track_id） |
| `/cerberus/tracks` | `cerberus_msgs/msg/DetectionArray` | ByteTrack 输出：同一份检测 + `track_id`/`vx_px`/`vy_px` |
| `/camera/color/camera_info` | `sensor_msgs/msg/CameraInfo` | 跟随测距所需相机内参 |
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | 跟随深度测距输入（可降级为单目地面法） |
| `/cerberus/mode/state` | `std_msgs/msg/String` | 任务层当前模式；follow 节点据此启停 |
| `/cerberus/nav/cancel` | `std_msgs/msg/String` | 模式切换时的导航撤销通知，内容为原因；由目标持有者自行 cancel |
| `/semantic_obstacles` | `sensor_msgs/msg/PointCloud2` | 语义投影障碍点云 |
| `/task_command` | `cerberus_msgs/msg/TaskCommand` | MQTT 桥默认下行 ROS 话题 |
| `/cerberus/task/command` | `cerberus_msgs/msg/TaskCommand` | 任务层监听的命令话题；目前只记录、不执行地点导航 |
| `/task_status` | `cerberus_msgs/msg/TaskStatus` | MQTT 桥默认订阅的任务状态话题 |
| `/cerberus/task/status` | `cerberus_msgs/msg/TaskStatus` | 跟随节点状态话题；可配置给 MQTT 桥订阅 |
| `/chassis/estop` | `std_srvs/srv/SetBool` | 锁存/解除软件急停 |
| `/chassis/clear_fault` | `std_srvs/srv/Trigger` | 请求清除底盘锁存故障 |
| `/cerberus/vision/set_vision` | `cerberus_msgs/srv/SetVision` | 视觉开关和运行时参数 |
| `/cerberus/mode/set_mode` | `cerberus_msgs/srv/SetMode` | 任务层模式切换；任务层运行时可用 |
| `/cerberus/mode/get_mode` | `std_srvs/srv/Trigger` | 查询任务层当前模式 |
| `/cerberus/voice/text` | `std_msgs/msg/String` | 离线语音识别文本 |
| `/cerberus/voice/intent` | `std_msgs/msg/String` | 语音命中模式命令时的意图 |
| `/cerberus/voice/status` | `std_msgs/msg/String` | 语音唤醒窗口状态事件 |
| `/cerberus/voice/level` | `std_msgs/msg/String` | 麦克风 RMS/peak/dBFS 与采集设备诊断信息 |
| `/cerberus/voice/release_mic` | `std_srvs/srv/SetBool` | 半双工语音节点借出/归还麦克风 |
| `/cerberus/local_command` | `std_msgs/msg/String` | 语音点位导航等本地命令入口，由 `remote_bridge` 消费 |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 点到点导航动作 |
| `/navigate_through_poses` | `nav2_msgs/action/NavigateThroughPoses` | Nav2 多点连续路径导航 |
| `/follow_waypoints` | `nav2_msgs/action/FollowWaypoints` | Nav2 按航点依次导航 |

`/cerberus/mode/set_mode` 仅在 `cerberus_task_cpp` 的 `mode_manager` 启动后存在。
`VerifyCode` 服务类型当前只有接口定义，没有对应服务服务器。

### 语音控制与麦克风排查

整机 `system.launch.py` 会启动离线语音节点；默认唤醒词为「小克」，唤醒后在
6 秒内说出模式命令或点位导航命令。命令映射、唤醒别名和设备参数见
[`cerberus_voice_cpp` 文档](src/cerberus_voice_cpp/README.md)。语音只切换模式或
请求点位导航，不直接发送速度，也不能解除急停。

```bash
# 看识别文本、唤醒状态和麦克风电平（实时电平独立于状态话题）
ros2 topic echo /cerberus/voice/text
ros2 topic echo /cerberus/voice/status
ros2 topic echo /cerberus/voice/level

# 核对 ALSA 采集设备号；默认采集设备为 hw:0,0
arecord -l

# 查整机语音节点日志
sudo journalctl -u cerberus-stack -f
```

若 `/cerberus/voice/level` 的说话 RMS 一直偏低，先检查 ALSA 设备号、麦克风连接
和声道；电平正常但无识别结果时，再检查 VAD 阈值、模型文件和节点日志。实时电平
只发布在 `/cerberus/voice/level`，不要并入 `/cerberus/voice/status`，后者是云端
网关与网页使用的状态机事件。

## 8. 录包与外场数据采集

录制 GPS、里程计、IMU、诊断和 TF：

```bash
ros2 bag record -o ~/gps_outdoor_test \
  /gps/fix /odom /imu /diagnostics /tf /tf_static
```

停止录制按 `Ctrl+C`。查看录包信息：

```bash
ros2 bag info ~/gps_outdoor_test
```

当前 `/gps/fix` 是底盘固件提供的原始定位数据；EKF 只融合 `/odom` 和 `/imu`。
工程尚未把 GPS/RTK 融合进定位，也没有经纬度到 `map` 坐标的转换，因此在此之前
不要用经纬度作为 Nav2 目标。

## 9. 4G 蜂窝链路

模块为 Quectel **EC20F**（`lsusb` 见 `2c7c:0125`），QMI 接口 `/dev/cdc-wdm0`，
网卡 `wwan0`，AT 口 `/dev/ttyUSB2`。当前实车为**中国电信卡**，APN `ctnet`。

### 9.1 诊断（不拨号）

```bash
apt-get install -y libqmi-utils        # 首次需要，提供 qmicli
sudo bash TOOLS/web/dial_4g_qmi.sh --diag
```

会打印两套状态，**以 AT 侧为准**：

| 来源 | 命令 | 是否可信 |
|---|---|---|
| QMI NAS | `qmicli --nas-get-serving-system` | **不可信**，常误报 `not-registered-searching` |
| AT | `AT+CEREG?` / `AT+COPS?` / `AT+CGATT?` | 可信 |

`+CEREG: 0,1` = LTE 已注册；`+COPS: 0,0,"CHN-CT",7` 中 `7` 表示 LTE；
`+CGATT: 1` = 已附着；`AT+CSQ` 的 25 约等于 -53 dBm。

### 9.2 拨号

```bash
sudo bash TOOLS/web/dial_4g_qmi.sh            # 电信 ctnet（默认）
sudo APN=cmnet bash TOOLS/web/dial_4g_qmi.sh  # 移动
sudo APN=3gnet bash TOOLS/web/dial_4g_qmi.sh  # 联通
```

脚本是**幂等**的：已有活跃 PDP 时跳过 `start-network`，只重配网卡。

成功后默认路由为双默认，**wifi 优先**：

```bash
ip route | grep default
# default via 192.168.137.1 dev wlan0 metric 600
# default via 10.84.30.249 dev wwan0 metric 700
```

只走 4G 验证出口：

```bash
curl -s --interface wwan0 https://ipinfo.io/ip
ping -c 10 -I wwan0 223.5.5.5
```

### 9.3 EC20 的四个坑（都已写进脚本）

| 现象 | 原因 | 处理 |
|---|---|---|
| `dhclient`/`udhcpc` 一直超时 | EC20 在 raw-ip 模式**不支持 DHCP** | 用 `--wds-get-current-settings` 读地址后手工 `ip addr`/`ip route` |
| `unknown device open flags 'hw-qmi'` | qmicli 1.32+ 已废弃该标志 | 改用 `--device-open-net='net-raw-ip|net-no-qos-header'` |
| `missing QoS or no-QoS header request` | raw-ip 必须同时给 QoS 选项 | 同上，别漏 `net-no-qos-header` |
| 重复拨号报 `PolicyMismatch` (79) | 已有活跃 PDP | 脚本会先查 `--wds-get-packet-service-status`，`connected` 就跳过 |

`wwan0` 的默认路由 metric 必须大于 `wlan0` 的 600，否则 4G 抢走默认路由会让
Tailscale 从 direct 降级到 DERP 中继，远程 SSH 和 Z: 盘全断。

### 9.4 掉线恢复

```bash
sudo bash TOOLS/web/reset_4g.sh          # 先试代理模式，再 USB 软复位
sudo bash TOOLS/web/reset_4g.sh --reset  # 只做 USB 软复位
sudo bash TOOLS/web/prefer_wifi.sh       # 强制 wifi 优先（可 --install 开机自启）
sudo bash TOOLS/web/test_4g_tailscale.sh # 验证只走 4G 时 Tailscale 仍可达
```

⚠️ **绝不要用 `usb_modeswitch -R`**：实测会把模块打到 `error -71` 后从总线
消失，只能断电恢复。

### 9.5 硬件层排查

模块完全不枚举（`/dev/cdc-wdm0` 不存在）时，先确认是硬件还是软件：

```bash
lsusb | grep 2c7c                    # 没有 -> 没上总线
for p in /sys/bus/usb/devices/1-1-port*; do
  echo "$(basename $p) disable=$(cat $p/disable) oc=$(cat $p/over_current_count)"
done                                  # 全 0 = 端口正常，没有过流保护
dmesg -C; dmesg -w | grep -iE 'usb 1-1|2c7c'   # 边看边插拔
```

**判定流程**：用同一根线插 U 盘 → U 盘认得到说明 hub/线/内核都好，
问题在模块本体；U 盘也不认说明线或 hub 坏。本次故障（2026-11）就是
**旧模块硬件损坏**：灯亮、零枚举、无过流、PC 上也不认，换新模块后即插即通。

`hub` 报 `Self Powered`（`bmAttributes=e0`）不代表外部适配器插着，
不带适配器时仍可能带不动 2A 峰值的蜂窝模块。

### 9.6 远程链路现状与限制

MQTT broker 跑在车上（`monitor_params.yaml` → `broker_host: 100.103.205.8`，
Tailscale IP），因此远程访问全程过 Tailscale。4G 是 CGNAT，**基本无法 P2P
打洞**，会退到 DERP 中继（延迟 150~400ms）。

| 链路 | 参数 | 4G 下的表现 |
|---|---|---|
| 遥测上行 | 0.5 Hz，QoS1 | 可忽略，扛得住 |
| 命令下行 | QoS1，`connect_async` + 1→30s 退避重连 | 可用，但断线期命令丢失（`clean_session=True`） |
| 人工遥控 | 网页 100ms/帧，`teleop_timeout=0.5s` 看门狗 | **临界**，抖动超 0.5s 即自动停车 |
| MJPEG 视频 | 640x480@8~10fps，1~3 Mbps | 最吃带宽，实测 4G 下卡顿明显 |

要在纯 4G 下可靠远程，需要把 broker 挪到有公网 IP 的云主机（车只做 client
主动出站），并开启 TLS、`clean_session=False`、LWT 在线状态；视频降到
320x240@5fps（约 250~400 kbps）。这部分**尚未实现**。
