# Cerberus ROS 2 工作区

本仓库是运行于 ROS 2 Humble 的机器人工作区。项目自有 ROS 包位于
`src/cerberus_*`；YDLIDAR 驱动以 Git 子模块形式位于 `src/ydlidar_ros2_driver`。

## 包结构

| 包 | 职责 |
|---|---|
| `cerberus_msgs` | 任务和视觉功能使用的 ROS 消息、服务接口 |
| `cerberus_description` | 机器人 URDF/Xacro、状态发布和模型可视化 |
| `cerberus_chassis` | 底盘串口驱动、安全管理、传感器/里程计/电池状态发布 |
| `cerberus_mapping` | SLAM Toolbox 建图、地图和 RViz 配置 |
| `cerberus_navigation` | Nav2 与 robot_localization EKF 的启动和参数 |
| `cerberus_vision` | 使用 Ascend NPU/DVPP 和 YOLOv5 的视觉节点 |
| `cerberus_monitor` | ROS↔MQTT 遥测桥与可选命令桥；配合 `TOOLS/web/panel.py` 提供网页控制台 |
| `cerberus_task` | 跟随人节点、移动模式管理和速度仲裁；巡检/航点模式没有独立的任务调度节点 |
| `cerberus_bringup` | 整机启动入口，组合底盘、雷达、建图、导航和视觉 |
| `ydlidar_ros2_driver` | YDLIDAR 官方 ROS 2 驱动子模块 |

## 系统实现的功能

这是一个运行在 Orange AI Pro 8 TOP 主控上的 ROS 2 履带式移动机器人软件栈，视觉推理由 Ascend NPU/CANN 支持，面向室内建图、定位、导航和视觉跟随。主要数据链路如下：

1. **底盘与传感器**：`cerberus_chassis` 通过串口与 STM32 双向通信，把速度指令换算为左右履带速度，并接收轮速、姿态、GPS、超声波、电池和底盘状态。它发布里程计、传感器话题及诊断信息，提供速度超时停车、软急停和故障清除接口。
2. **机器人模型与坐标系**：`cerberus_description` 提供履带底盘、相机、雷达、IMU、GPS 和超声波的 URDF/Xacro 模型及 TF。`cerberus_navigation` 用 EKF 融合轮速与 IMU；Nav2 负责全局路径规划、局部 DWB 避障和速度平滑。
3. **室内建图与定位**：`cerberus_mapping` 可选择 Cartographer 2D 或 SLAM Toolbox 建图。整机 bringup 可使用 SLAM Toolbox 定位或 AMCL 定位，并加载预先保存的室内地图；地图和 SLAM posegraph 是不同格式，不能互换。
4. **视觉感知与语义避障**：Astra RGB-D 提供彩色图和深度数据；C++ 视觉节点在 Ascend NPU 上运行 YOLOv5s OM 模型，ByteTrack 为检测目标分配轨迹 ID。语义投影把检测框内的深度转换为 3D 障碍物，供 Nav2 代价地图使用，补充二维雷达看不到的低矮物体区域。
5. **视觉跟随**：`follow_person` 选择并锁定 person 目标，优先使用检测框内深度测距，深度不可用时可按相机几何和地面约束估距；在目标后方生成 Nav2 导航目标，并结合雷达新鲜度、近障和目标丢失状态停止跟随。默认目标跟随距离约 1 m。
6. **任务模式与速度仲裁**：启用任务层后，`mode_manager` 在 idle、follow、patrol、waypoint、teleop、estop 等模式间切换，只转发当前模式的速度源，并做限幅、切换静默和源超时停车。默认整机 `bringup.launch.py` 不启用任务层；`system.launch.py` 默认以 follow 模式启动。`patrol` 由 `patrol_executor` 按 `config/patrol_route.yaml` 依次下发 Nav2 目标，支持失败重试、人工跳过和切模式续跑；`waypoint` 仍只转发 Nav2 速度，需外部下发目标。离开移动模式时 `mode_manager` 广播 `/cerberus/nav/cancel`，由目标持有者自行取消，避免旧目标残留。
7. **远程监控与网页控制**：`cerberus_monitor` 的基础节点将任务状态和位姿经 MQTT 上报、把 MQTT 命令转成 ROS 任务消息；可选 `remote_bridge` 负责模式切换、室内导航/航点、遥控、急停、重新定位和遥测。`TOOLS/web/panel.py` 提供网页任务按钮、方向键遥控、状态与回执显示；视频由单独的 MJPEG 服务提供，不属于 MQTT 命令桥。

### 能力边界

- 已有实机验证的核心链路包括室内建图/定位/导航、视觉跟随和语义障碍进入 Nav2 代价地图；性能数据均为 Orange AI Pro 8 TOP 上的实测记录，统计样本量和效果局限见 [PROJECT_SUMMARY.md](PROJECT_SUMMARY.md) 与 [PROJECT_REPORT.md](PROJECT_REPORT.md)。
- 预测式时变椭圆障碍占位已经实现并接入代价地图，但现有实测不足以证明它比固定圆盘有更好的通行效果；跟踪 ID 跳变会使速度估计退化。
- 室外 GPS/RTK 融合与经纬度导航未实现；远程室外导航命令会返回不支持。没有 Gazebo/Isaac 仿真，也没有相机标定流程。
- 网页面板默认只监听本机；若配置为 `0.0.0.0`，必须限制在可信局域网或 VPN 内。面板当前没有身份认证，不应直接暴露到公网。

## 整机运行入口

在已安装依赖并构建工作区后，基础整机入口启动机器人、定位和 Nav2；演示入口还会启动任务层及 MQTT 监控桥：

```bash
ros2 launch cerberus_bringup bringup.launch.py
ros2 launch cerberus_bringup system.launch.py
```

`system.launch.py` 默认需要本机或指定地址的 MQTT broker（默认 `127.0.0.1:1883`）。网页面板可单独启动：

```bash
python3 TOOLS/web/panel.py --host 127.0.0.1 --port 8080 \
	--broker 127.0.0.1 --device cerberus_01
```

面板使用 MQTT 命令链路，需要 `remote_bridge` 已运行；打开真实视频还需要相机视频服务。各 launch 参数和硬件依赖见对应功能包文档。

ROS 包内部按标准职责组织：Python 包代码放入同名模块目录，C++ 实现放入
`src/`、公共头文件放入 `include/<包名>/`，运行参数和启动文件分别放入
`config/`、`launch/`。模型、地图、URDF 和 RViz 文件由各自的功能包管理，
不放入 `build/`、`install/` 或 `log/`。

## 外部依赖

这些依赖有意不复制进工作区：ROS 发行版、硬件驱动/工具链和平台二进制与
Ubuntu、CPU 架构及 Orange AI Pro 8 TOP / Ascend 硬件相关；复制整个系统安装目录既不能保证
可移植，也会破坏系统包管理。

| 依赖 | 用途 | 管理方式 |
|---|---|---|
| ROS 2 Humble、ament、launch、消息包 | 所有 ROS 包 | 在目标系统安装；各 ROS 包依赖写入 `package.xml` |
| Nav2、SLAM Toolbox、robot_localization、RViz、Xacro | 导航、建图和模型 | 在目标 ROS 环境安装；由包清单声明 |
| OpenCV、pyserial、paho-mqtt、PyYAML | 图像处理、串口、监控 | 使用系统包/rosdep 安装；由包清单声明 |
| `teleop_twist_keyboard`、`xdpyinfo` | 根目录遥控与 RViz 显示脚本 | 工作区脚本的可选运行依赖，不属于 ROS 功能包自身 |
| YDLIDAR SDK (`ydlidar_sdk`) | 编译雷达驱动 | 单独安装与所用雷达/架构兼容的 SDK；上游驱动通过 CMake 查找它 |
| Ascend CANN 与 ACLLite (`Common`、`DVPPLite`、`OMExecute`) | 视觉 NPU 推理和 DVPP 图像处理 | 在 Orange AI Pro 8 TOP 目标机安装并编译；通过 `ASCEND_HOME_PATH`、`ACLLITE_ROOT` 指定路径 |
| 相机、雷达和底盘串口设备 | 运行时硬件 | 由目标设备提供；设备节点通过参数配置 |

视觉包默认在 `src/cerberus_vision/models/yolov5s.om` 随包提供模型。该 OM
模型是面向 Ascend 的编译产物，不是通用 CPU 模型；更换硬件或 CANN 版本时，
需确认模型兼容性。地图文件由建图流程生成并保存在
`src/cerberus_mapping/maps/`。

视觉包默认查找 `/usr/local/Ascend/ascend-toolkit/latest` 和
`$HOME/ACLLite`。非默认安装位置请在构建前设置：

```bash
export ASCEND_HOME_PATH=/path/to/ascend-toolkit
export ACLLITE_ROOT=/path/to/ACLLite
```

YDLIDAR 驱动源码在工作区内，但其 SDK 仍需单独安装。当前驱动源码树含有本地
修改；不要在未保存这些修改前运行会切换子模块版本的操作。全新克隆仓库时，
先初始化子模块：

```bash
git submodule update --init --recursive
```

## 安装依赖和构建

首次在一台已配置 ROS 2 Humble 的系统上使用时，初始化 rosdep（若尚未初始化）
并安装包清单可解析的依赖：

```bash
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
```

`rosdep` 不会安装 Ascend CANN、ACLLite 或所有厂商提供的 YDLIDAR SDK；这些
硬件相关依赖需按上一节单独安装。然后构建并加载工作区：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

整机启动示例：

```bash
ros2 launch cerberus_bringup bringup.launch.py
```

## 底盘传感器与电源

`cerberus_chassis` 解析 STM32 上行遥测帧后对外发布 `/odom`、`/imu`、
`/gps/fix`、`/ultrasonic/*`、`/battery_state` 和 `/diagnostics`。

电池电压由固件用 PA4（ADC1_IN4）采样分压后的电压，并装入上行帧尾
（`off 54 batt_mv` u16、`off 56 batt_pct` u8）；驱动默认以 1 Hz 发布
`sensor_msgs/msg/BatteryState` 到 `/battery_state`，同时在 `/diagnostics` 里
给出 `batt_mv` / `batt_v` / `batt_pct`。`batt_mv=0`（`present=false`）表示
ADC 采样未就绪，`batt_pct=0xFF`（`percentage=NaN`）表示电量未知。

电量百分比由固件 `SYSTEM/power/power_mon.h` 中的分压比与空/满电压阈值决定，
换电池必须同步修改这几个宏；否则电压读数正确而百分比没有意义。分压比还要
保证满电时 PA4 电压不超过 3.3 V。

GPS 电源（PA15 `GPSON_OFF`）由固件启动时固定使能，协议中既没有开关命令也不
上报该引脚状态，因此无法从 ROS 侧区分「GPS 断电」和「GPS 无定位」。判断 GPS
是否工作请看 `/gps/fix` 是否有输出、`/diagnostics` 里的 `gps_sat`；需要直接看
电源使能位时用固件调试串口的 `PWR` 行。命令与排查步骤见
`CONTROL_COMMANDS.md` 第 2 章「电池与电源监视」。

## 工作区文件管理

`build/`、`install/`、`log/` 是 colcon 生成目录，已加入 `.gitignore`，供后续
新文件忽略。它们目前已有文件被 Git 跟踪；此处没有取消跟踪或删除这些本地
文件。要改变已有跟踪状态，需另行确认并单独处理。

仓库根目录的 `mapping.sh`、`teleop.sh`、`save_map.sh` 是工作区级操作脚本。
一次性验证脚本（`verify_ros_chain.sh` 等）与调试残留已归档到 `TOOLS/_archive/`。

根目录的 `rdk_x5_comm.py` 是不依赖 ROS 的串口调试工具，协议实现随附为
`x5_protocol.py`；底盘 ROS 包也保留一份同内容模块，以便单独构建和安装。
两份协议定义须保持同步。STM32 固件工程不在此工作区中；串口联调前需确认
固件与上位机协议一致。工具内置离线黄金帧自检：

```bash
python3 -B rdk_x5_comm.py --selftest
```
