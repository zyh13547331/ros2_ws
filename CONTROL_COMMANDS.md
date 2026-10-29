# Cerberus 工程控制命令手册

本文按当前 ROS 2 工程实际实现整理，包含启动、底盘、导航、建图、视觉、
监控/MQTT 和常用排查命令。命令默认在机器人本机执行，ROS 2 发行版为
Humble，工作区为 `~/ros2_ws`。

> **功能边界：** 底盘速度控制、急停、Nav2 导航、视觉运行时控制和 MQTT
> 命令转发已有实现。`cerberus_task` 当前由 `COLCON_IGNORE` 排除，MQTT
> 下发的 `TaskCommand` 目前只是发布到 ROS 话题，没有任务执行器将它转换为
> Nav2 目标；网页、GPS/RTK 融合和经纬度导航也尚未实现。

## 0. 打开终端与查看命令

每个新终端先加载 ROS 和工作区环境：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

列出已安装的包/启动文件/参数：

```bash
ros2 pkg list | grep '^cerberus'
ros2 pkg executables cerberus_chassis
ros2 pkg executables cerberus_monitor
ros2 launch <包名> <启动文件>.launch.py --show-args
```

`ros2 launch` 运行的是当前已安装的工作区版本。如果 `--show-args` 与本文或
`src/` 下启动文件不一致，先重新构建再使用：

```bash
cd ~/ros2_ws
colcon build --packages-up-to cerberus_bringup
source install/setup.bash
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
ros2 launch cerberus_bringup bringup.launch.py
```

默认启动底盘、雷达、相机/视觉、EKF、SLAM Toolbox 定位和 Nav2；启动按阶段
延时。当前默认使用 `slam_map` 指向的 posegraph。若需 AMCL 加静态地图：

```bash
ros2 launch cerberus_bringup bringup.launch.py \
  localization:=amcl \
  map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1029.yaml
```

只启动底盘、雷达、传感器等而不启动 Nav2：

```bash
ros2 launch cerberus_bringup bringup.launch.py use_navigation:=false
```

纯导航时关闭相机和视觉以节省计算资源：

```bash
ros2 launch cerberus_bringup bringup.launch.py \
  use_vision:=false use_camera:=false
```

如果相机已在另一个终端启动，可以让 bringup 不重复启动它：

```bash
ros2 launch cerberus_bringup bringup.launch.py use_camera:=false
```

启动 RViz：

```bash
ros2 launch cerberus_bringup bringup.launch.py rviz:=true
```

覆盖地图和初始位姿示例：

```bash
ros2 launch cerberus_bringup bringup.launch.py \
  localization:=amcl \
  map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1029.yaml \
  initial_pose:="1.2,-0.5,90"
```

`initial_pose` 格式为 `x,y,yaw`：位置单位米，yaw 单位度、逆时针为正。留空时
AMCL 使用 Nav2 参数文件的初始位姿；RViz 也可用 “2D Pose Estimate” 设置。
SLAM Toolbox 定位应传不带扩展名的 posegraph 前缀：

```bash
ros2 launch cerberus_bringup bringup.launch.py \
  localization:=slam_toolbox \
  slam_map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1029
```

AMCL 已启动后，也可单独发布初始位姿：

```bash
ros2 run cerberus_bringup set_initial_pose.py \
  --ros-args -p pose:="1.20,-0.50,90"
```

启动时序/传感器帧率可覆盖：

```bash
ros2 launch cerberus_bringup bringup.launch.py \
  color_fps:=10 depth_fps:=10 \
  chassis_delay:=6.0 lidar_delay:=12.0 camera_delay:=16.0
```

不要为方便随意设置 `stagger:=false`：分步启动是为了降低上电电流峰值。常用
启动参数如下；完整参数可用 `--show-args` 查看。

| 参数 | 默认值 | 用途 |
|---|---:|---|
| `use_navigation` | `true` | 是否启动 Nav2 |
| `use_ekf` | `true` | 是否用轮速和 IMU 发布融合里程计 TF |
| `use_vision` / `use_camera` | `true` / `true` | 视觉处理/深度相机开关 |
| `color_fps` / `depth_fps` | `20` / `10` | 相机彩色/深度帧率 |
| `localization` | `slam_toolbox` | `slam_toolbox` 或 `amcl` |
| `slam_map` | 默认房间前缀 | SLAM Toolbox `.posegraph`/`.data` 前缀 |
| `map` | 默认地图 YAML | AMCL 使用的地图 YAML |
| `global_map` | 空 | SLAM Toolbox 定位配对的全局栅格 YAML；默认尝试 `<slam_map>.yaml` |
| `initial_pose` | 空 | 初始位姿 `x,y,yaw` |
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
ros2 launch cerberus_chassis chassis_driver.launch.py
```

常用覆盖参数：

```bash
ros2 launch cerberus_chassis chassis_driver.launch.py \
  port:=/dev/ttyAMA2 baud:=115200 track_mm:=211 \
  cmd_timeout:=0.5 publish_tf:=false
```

启用 EKF 时必须 `publish_tf:=false`，避免底盘和 EKF 同时发布
`odom -> base_footprint`。底盘配置文件还包括 `odom_rate`、`imu_rate`、
`gps_rate`、`ultrasonic_rate`、`seq_file` 和 `imu_invert_yaw`。

### 速度控制

底盘订阅 `/cmd_vel`（`geometry_msgs/msg/Twist`）。`linear.x` 单位 m/s，
`angular.z` 单位 rad/s。车体是差速履带；驱动会按轮距换算左右轮速度，底盘
固件的单轮上限为 ±300 mm/s。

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

`/gps/fix` 在固件无定位时不发布；配置频率默认 1 Hz。

## 3. 建图与地图保存

默认 Cartographer 建图：

```bash
ros2 launch cerberus_mapping mapping.launch.py rviz:=true
```

切换 SLAM Toolbox：

```bash
ros2 launch cerberus_mapping mapping.launch.py \
  backend:=slam_toolbox rviz:=true
```

常用建图参数：

| 参数 | 默认值 | 用途 |
|---|---|---|
| `backend` | `cartographer` | `cartographer` 或 `slam_toolbox` |
| `use_ekf` | `true` | 融合轮速和 IMU；关闭时底盘发布里程计 TF |
| `rviz` | `false` | 启动建图 RViz |
| `stagger` | `true` | 分步启动 |
| `slam_only` | `false` | 只启动 SLAM，复用外部已启动的传感器 |
| `chassis_delay` / `lidar_delay` | `6` / `12` 秒 | 底盘/雷达启动延时 |
| `ekf_delay` / `slam_delay` | `18` / `24` 秒 | EKF/SLAM 启动延时 |
| `rviz_delay` | `30` 秒 | RViz 启动延时 |
| `fixed_resolution` / `stamp_mode` | 自动配对 | 高级雷达覆盖项；通常不要手动改，须与 `backend` 匹配 |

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

## 4. Nav2 导航命令

### 查看导航动作与状态

```bash
ros2 action list
ros2 action info /navigate_to_pose
ros2 topic echo /map --once
ros2 topic echo /odometry/filtered --once
```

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

多点任务也可使用 `/follow_waypoints`，但它与经过途经点的路径导航语义不同；
查看接口和服务端状态：

```bash
ros2 action info /navigate_through_poses
ros2 action info /follow_waypoints
```

**发送真实导航目标前先检查传感器。** `/scan` 必须持续有新数据（本车 X4 通常
约 8 Hz）；若 `ros2 topic hz /scan` 没有频率或超时，先排查雷达/USB/串口，
不要通过放宽超时或关闭告警来继续导航。Nav2 的
`/scan observation buffer has not been updated` 表示局部代价地图没有新激光数据，
控制器会中止路径跟踪；它不是单纯的显示噪声。

```bash
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic echo /diagnostics --once
```

目前工程提供 Nav2 的多点动作服务端，但网页/MQTT `TaskCommand` 到这些动作的
任务执行器尚未实现；不要把 MQTT 下发当作已经具备多点导航能力。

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

## 5. 相机、视觉和语义障碍

整套深度相机 + 检测 + 语义投影：

```bash
ros2 launch cerberus_vision depth_semantic.launch.py
```

单独启动视觉节点（默认订阅相机彩色图）：

```bash
ros2 launch cerberus_vision vision.launch.py
```

主要启动参数：

| 启动文件 | 参数 | 默认值 | 用途 |
|---|---|---:|---|
| `depth_semantic.launch.py` | `start_camera` / `start_vision` / `start_projection` | `true` | 分别启动相机、检测、投影 |
| 同上 | `color_fps` / `depth_fps` | `20` / `10` | 相机帧率 |
| 同上 | `publish_mount_tf` | `true` | 独立启动时补相机静态 TF；bringup 下设 `false` |
| 同上 | `camera_x/y/z` | `0.1305/-0.058/0.150` | 相机安装平移，米 |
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
ros2 param set /cerberus_vision vision_enabled false
ros2 param set /cerberus_vision vision_enabled true
ros2 param set /cerberus_vision confidence_threshold 0.35
ros2 param set /cerberus_vision infer_interval 3
ros2 param set /cerberus_vision enable_classes "['person']"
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

启动 MQTT 桥：

```bash
ros2 launch cerberus_monitor monitor.launch.py
ros2 launch cerberus_monitor monitor.launch.py \
  broker_host:=192.168.1.10 device_id:=cerberus_02 mqtt_client_id:=c02
```

MQTT 参数还可通过 launch 参数覆盖：`broker_host`、`broker_port`、`keepalive`、
`qos`、`username`、`password`、`device_id`、`mqtt_client_id`、
`mqtt_topic_prefix`、`position_interval`、`task_status_topic`、`odom_topic`、
`task_command_topic`、`params_file`。

默认 MQTT 主题：

| 方向 | 主题 | 内容 |
|---|---|---|
| ROS -> MQTT | `cerberus/<device_id>/position` | 周期上报 `/odom` 的位置和四元数；是 odom 局部坐标 |
| ROS -> MQTT | `cerberus/<device_id>/task_status` | 上报任务状态话题的任务编号、状态、进度和说明 |
| MQTT -> ROS | `cerberus/<device_id>/command` | JSON 转成 `cerberus_msgs/msg/TaskCommand` 并发布到 `task_command` |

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

> **当前仅转发，不会驱动车辆导航。** 尚无代码订阅 `task_command` 并解析
> `target_location`/调用 `/navigate_to_pose`。不要把该 MQTT 示例当成已实现的
> 网页导航功能。`TaskStatus` 也需要任务执行器发布才会有实际状态。

## 7. 常用话题与服务速查

| 名称 | 类型 | 用途 |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 底盘速度输入 |
| `/odom` | `nav_msgs/msg/Odometry` | 底盘里程计 |
| `/imu` | `sensor_msgs/msg/Imu` | IMU 数据 |
| `/gps/fix` | `sensor_msgs/msg/NavSatFix` | 原始 GPS；无 fix 时不发布 |
| `/ultrasonic/left`、`/ultrasonic/center`、`/ultrasonic/right` | `sensor_msgs/msg/Range` | 超声数据 |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 底盘链路、故障、GPS fix/卫星数等 |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF 融合里程计 |
| `/map` | `nav_msgs/msg/OccupancyGrid` | 静态地图或 SLAM 地图，依当前启动模式而定 |
| `/scan` | `sensor_msgs/msg/LaserScan` | 雷达扫描 |
| `/cerberus/detections` | `cerberus_msgs/msg/DetectionArray` | YOLO 检测 |
| `/semantic_obstacles` | `sensor_msgs/msg/PointCloud2` | 语义投影障碍点云 |
| `/task_command` | `cerberus_msgs/msg/TaskCommand` | MQTT 桥下行命令转发 |
| `/task_status` | `cerberus_msgs/msg/TaskStatus` | MQTT 桥订阅的任务状态 |
| `/chassis/estop` | `std_srvs/srv/SetBool` | 锁存/解除软件急停 |
| `/chassis/clear_fault` | `std_srvs/srv/Trigger` | 请求清除底盘锁存故障 |
| `/cerberus/vision/set_vision` | `cerberus_msgs/srv/SetVision` | 视觉开关和运行时参数 |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 点到点导航动作 |

`SetMode`、`VerifyCode` 服务类型当前只在 `cerberus_msgs` 中定义，没有发现对应
服务服务器；不能直接调用它们实现业务操作。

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
