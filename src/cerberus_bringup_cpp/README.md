# cerberus_bringup_cpp

整机启动入口。本包**没有常驻节点**（除一个一次性工具），职责是把各功能包的
launch 编排成一整套上电顺序，并把命令行参数翻译成各包需要的覆盖。

## 可执行

| 可执行 | 用途 |
|---|---|
| `set_initial_pose` | 给 amcl 下发初始位姿的一次性工具。以 `TRANSIENT_LOCAL` QoS 发布 `/initialpose`，等 DDS 发现完成后连发几帧再退出。**QoS 必须保持 TRANSIENT_LOCAL**：amcl 侧订阅要求如此，写错会静默收不到；节点还带硬超时，发完或超时必退出，不会常驻 |

```bash
ros2 run cerberus_bringup_cpp set_initial_pose x:=1.5 y:=0.3 yaw:=90
```

## 两个入口

### bringup.launch.py —— 纯车辆侧

底盘 + URDF + 雷达 + EKF + slam/amcl 定位 + Nav2 + 视觉 + 任务层（可选）。
不含 MQTT 监控链路。

```bash
ros2 launch cerberus_bringup_cpp bringup.launch.py
ros2 launch cerberus_bringup_cpp bringup.launch.py use_task:=false        # 纯导航
ros2 launch cerberus_bringup_cpp bringup.launch.py localization:=amcl slam_map:=.../maps/room_1029.yaml
```

关键参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `use_task` | false | 是否起任务层（mode_manager + 模式节点）。开启后底盘改订 `cmd_vel_mux` |
| `task_mode` | idle | 上电模式：idle / follow / waypoint / estop / teleop |
| `use_lidar` / `use_camera` / `use_vision` / `use_navigation` | true | 模块开关；关相机必须关视觉（视觉订相机的彩色流）；雷达开时底盘启用失流锁存停车 |
| `localization` | slam | `slam`（slam_toolbox 定位）或 `amcl`（需已有地图） |
| `use_ekf` | true | 轮速+IMU 融合出 odom TF |
| `stagger` | true | 分步上电：底盘 5s → 雷达 10s → 相机 14s → EKF 15s → 视觉 18s → slam 20s → Nav2 20s。false 仅排查用，会拉大电流 |
| `rviz` | false | 车上一般不开，吃 CPU |

### system.launch.py —— 演示/生产入口

= bringup + monitor（monitor_node + remote_bridge，延后 50s）+ voice + cloud。
`cerberus-stack.service` 用的就是它。
视频 relay 默认只监听 `127.0.0.1`，由面板同源反代；只有确需从可信网络直接访问时，
才显式设置 `web_video_host:=0.0.0.0`。

语音节点使用 `cerberus_voice_cpp/config/voice_params.yaml` 中的模型和 ALSA 参数；
`voice.launch.py` 的唤醒词默认值为「小克」。云端网关依赖语音状态话题，且通过
`/cerberus/voice/release_mic` 协调半双工麦克风。语音接口与音频处理细节见
[`cerberus_voice_cpp` 文档](../cerberus_voice_cpp/README.md)。

```bash
ros2 launch cerberus_bringup_cpp system.launch.py
ros2 launch cerberus_bringup_cpp system.launch.py with_bridge:=false   # 只遥测不接命令
ros2 launch cerberus_bringup_cpp system.launch.py broker_host:=192.168.1.10
```

## 编排约定（改 launch 前必读）

- **依赖顺序**：相机必须早于视觉（视觉要等第一帧 camera_info）；EKF 晚于底盘
  和雷达；slam 晚于 EKF；Nav2 晚于 map->odom 存在。navigation.launch.py 内部
  还会再错峰 8s 等定位链就绪，否则 planner_server 会卡在 activate。
- **TF 唯一发布者**：启用 EKF 时底盘必须 `publish_tf:=false`，否则底盘和 EKF
  同时发 odom->base_footprint，表现为地图/点云持续抖动。
- **速度入口**：`use_task:=true` 时底盘 remap 到 `cmd_vel_mux`，`cmd_vel` 留给
  各模式自己用（Nav2 的输出话题就是 cmd_vel）。remap 的 from 必须写相对名
  `cmd_vel`，写绝对名 `/cmd_vel` 匹配不上节点内部相对名，会静默失效。
- **rclcpp 参数类型**：launch 覆盖数值/布尔参数必须用
  `ParameterValue(..., value_type=int/float/bool)` 显式定型。rclcpp 不像 rclpy
  会自动转换，类型不符节点直接起不来（"Wrong parameter type"）。
- **包缺失容错**：include 别的包前先 `get_package_share_directory` try/except，
  包没装时报一句中文警告跳过该模块，不能把整机拖挂。

## 历史

本包原来是 ament_python（`cerberus_bringup`），2026-11 移植
`set_initial_pose.py` 为 C++ 时改为 ament_cmake。
