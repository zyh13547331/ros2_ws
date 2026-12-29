# Cerberus ROS 2 工作区

本仓库是运行于 ROS 2 Humble 的机器人工作区。项目自有 ROS 包位于
`src/cerberus_*`；YDLIDAR 驱动以 Git 子模块形式位于 `src/ydlidar_ros2_driver`。
项目阶段与主要变更记录见[开发日志](DEVELOPMENT_LOG.md)。

## 包结构

`src/` 下全部是 ament_cmake 包，含 C++ 代码的统一带 `_cpp` 后缀，纯配置包
（description / mapping / navigation / msgs）不带。原 ament_python 包骨架已整体
撤出 `src/`（见 `_archive/python_pkg_skeletons/`），各包详情见其目录下 README。

| 包 | 职责 |
|---|---|
| `cerberus_msgs` | 共享 ROS 消息/服务接口（Detection、TaskStatus、SetMode 等） |
| `cerberus_description` | URDF/Xacro 模型、TF 静态变换、RViz 配置 |
| `cerberus_chassis_cpp` | 底盘串口驱动（STM32 协议）、安全管理、里程计/IMU/超声/电池发布 |
| `cerberus_navigation` | robot_localization EKF + Nav2 的启动与参数（纯配置） |
| `cerberus_mapping` | SLAM Toolbox / Cartographer 建图、地图文件、RViz（纯配置） |
| `cerberus_explore_cpp` | 自主建图集成层：上游 `frontier_exploration_ros2` 探索 + 状态桥接，只发 Nav2 目标 |
| `cerberus_vision_cpp` | RDK X5 BPU（hbDNN）YOLO11 检测 + ByteTrack + 语义投影 |
| `cerberus_follow_cpp` | 视觉跟随节点 `follow_person` |
| `cerberus_task_cpp` | 模式管理与速度仲裁 `mode_manager`（idle/follow/waypoint/teleop/estop） |
| `cerberus_monitor_cpp` | ROS↔MQTT 遥测桥 + 命令桥（`monitor_node` / `remote_bridge`） |
| `cerberus_cloud_cpp` | 云端导购网关：云端回复→播报，含离线兜底 |
| `cerberus_voice_cpp` | 离线语音：ALSA 音频转换、Silero VAD、SenseVoice 唤醒/命令识别与点位导航（[包文档](src/cerberus_voice_cpp/README.md)） |
| `cerberus_probe_cpp` | 本机探针 `ros_probe_cpp`（网页建图/地图/系统总览后端，:8095） |
| `cerberus_bringup_cpp` | 整机启动入口（`bringup.launch.py` / `system.launch.py`） |
| `ros2_astra_camera` | Astra RGB-D 官方驱动（上游，不改动） |
| `ydlidar_ros2_driver` | YDLIDAR 官方驱动子模块（上游） |

## 系统实现的功能

这是一个运行在 RDK X5 主控上的 ROS 2 履带式移动机器人软件栈，视觉推理由 RDK X5 BPU（hbDNN）支持，面向室内建图、定位、导航和视觉跟随。主要数据链路如下：

1. **底盘与传感器**：`cerberus_chassis_cpp` 通过串口与 STM32 双向通信，把速度指令换算为左右履带速度，并接收轮速、姿态、GPS、超声波、电池和底盘状态。它发布里程计、传感器话题及诊断信息，提供速度超时停车、软急停和故障清除接口。
2. **机器人模型与坐标系**：`cerberus_description` 提供履带底盘、相机、雷达、IMU、GPS 和超声波的 URDF/Xacro 模型及 TF。`cerberus_navigation` 用 EKF 融合轮速与 IMU；Nav2 负责全局路径规划、局部 DWB 避障和速度平滑。
3. **室内建图与定位**：`cerberus_mapping` 可选择 Cartographer 2D 或 SLAM Toolbox 建图。整机 bringup 可使用 SLAM Toolbox 定位或 AMCL 定位，并加载预先保存的室内地图；地图和 SLAM posegraph 是不同格式，不能互换。建图也能由 `cerberus_explore_cpp` 驱动的 `frontier_exploration_ros2`（上游成熟 frontier 探索算法）自主完成（`mapping.launch.py explore:=true`，网页「自主探索」勾选）：它在 `/map` 上找未探索边界、用 Nav2 逐个目标点探索，探完原地停车等保存。
4. **视觉感知与语义避障**：Astra RGB-D 提供彩色图和深度数据；C++ 视觉节点在 RDK X5 BPU 上运行 YOLO11n 模型，ByteTrack 为检测目标分配轨迹 ID。语义投影把检测框内的深度转换为 3D 障碍物，供 Nav2 代价地图使用，补充二维雷达看不到的低矮物体区域。
5. **视觉跟随**：`follow_person` 选择并锁定 person 目标，优先使用检测框内深度测距，深度不可用时可按相机几何和地面约束估距；在目标后方生成 Nav2 导航目标，并结合雷达新鲜度、近障和目标丢失状态停止跟随。默认目标跟随距离约 1 m。
6. **任务模式与速度仲裁**：启用任务层后，`mode_manager` 在 idle、follow、waypoint、teleop、estop 等模式间切换，只转发当前模式的速度源，并做限幅、切换静默和源超时停车。默认整机 `bringup.launch.py` 不启用任务层；`system.launch.py` 默认以 follow 模式启动。`waypoint` 只转发 Nav2 速度，目标点由语音/远程（`remote_bridge`）下发。离开移动模式时 `mode_manager` 广播 `/cerberus/nav/cancel`，由目标持有者自行取消，避免旧目标残留。
7. **远程监控与网页控制**：`cerberus_monitor_cpp` 的基础节点将任务状态和位姿经 MQTT 上报、把 MQTT 命令转成 ROS 任务消息；可选 `remote_bridge` 负责模式切换、室内导航/航点、遥控、急停、重新定位和遥测。`TOOLS/web/panel.py` 提供网页任务按钮、方向键遥控、状态与回执显示；视频由单独的 MJPEG 服务提供，不属于 MQTT 命令桥。建图控制由只在车上跑的本机探针 `cerberus_probe_cpp` 的 `ros_probe_cpp` 提供：控制台经 `/probe/*` 反代访问它，可在网页上起停建图（`mapping.launch.py`，含任务层以便遥控落车）、实时预览 `/map`（叠加车位姿）、保存/列出/删除地图，并展示「系统总览」（全部节点/话题/服务与传感器频率）。
8. **离线语音控制**：`cerberus_voice_cpp` 直接从 ALSA 采集并转换为 16 kHz 单声道 S16，使用 Silero VAD + SenseVoice 在板端识别；默认唤醒词为「小克」，可在短窗口内执行模式命令或通过 `remote_bridge` 导航到命名点位。语音不直接发布速度，也不能解除急停；音频格式协商、麦克风诊断话题和参数见[语音包文档](src/cerberus_voice_cpp/README.md)。

### 能力边界

- 已有实机验证的核心链路包括室内建图/定位/导航、视觉跟随、语义障碍进入 Nav2
  代价地图，以及网页控制台的建图全生命周期（与整机栈互斥切换、`/map` 实时预览、
  保存/列表/删除地图）。**性能数据已改为 RDK X5 实测**（检测 8~10Hz、雷达 8.4Hz、
  断电重启 5/5 自启成功等），记录在 [TOOLS/migrate_x5/README.md](TOOLS/migrate_x5/README.md)；
  原 Orange AI Pro 8 TOP 的旧数据已作废，不得混用。统计样本量和效果局限见各包 README。
- 预测式时变椭圆障碍占位已经实现并接入代价地图，但现有实测不足以证明它比固定圆盘有更好的通行效果；跟踪 ID 跳变会使速度估计退化。
- 自主建图（frontier 探索）已改用上游 `frontier_exploration_ros2` v1.6.1 并在仿真公寓验证四房间完整探索（231s，边界耗尽后自动结束），**尚未实车跑完整探索**：门坎、玻璃、家具底下这类"到了也探不出来"的地方靠 frontier suppression 临时跳过；履带里程计漂移会随距离累积，单次建议限定单房间/单层尺度。
- 室外 GPS/RTK 融合与经纬度导航未实现；远程室外导航命令会返回不支持。没有 Gazebo/Isaac 仿真，也没有相机标定流程。
- 网页面板默认只监听本机；若配置为 `0.0.0.0`，必须限制在可信局域网或 VPN 内。面板当前没有身份认证，不应直接暴露到公网。

## 整机运行入口

**车上正常运行不需要手动起进程**：`cerberus-stack`（整机定位导航栈）、
`cerberus-panel`（网页控制台 :8080）、`cerberus-probe`（建图探针 127.0.0.1:8095）
已注册为 systemd 开机自启，上电即全部拉起：

```bash
sudo systemctl status cerberus-stack cerberus-panel cerberus-probe
sudo journalctl -u cerberus-stack -f        # 或看 /var/log/cerberus/*.log
```

手动/前台启动（调试用）：基础入口只起机器人与定位导航；演示入口额外起任务层
与 MQTT 监控桥：

```bash
ros2 launch cerberus_bringup_cpp bringup.launch.py
ros2 launch cerberus_bringup_cpp system.launch.py
```

> 建图**推荐直接在网页点"开始建图"**（见下）；命令行方式为
> `ros2 launch cerberus_mapping mapping.launch.py backend:=slam_toolbox use_task:=true task_mode:=teleop`。
> 自主探索是同一入口加 `explore:=true`（隐含任务层 + `waypoint` 模式 + Nav2），或在网页勾选「自主探索」。
> 两者都会占用雷达串口与 odom TF，必须先 `sudo systemctl stop cerberus-stack`；
> 网页建图会自动做这个互斥并在结束后恢复整机栈。

`system.launch.py` 默认需要本机或指定地址的 MQTT broker（默认 `127.0.0.1:1883`）。网页面板可单独启动：

```bash
python3 TOOLS/web/panel.py --host 127.0.0.1 --port 8080 \
	--broker 127.0.0.1 --device cerberus_01
```

面板使用 MQTT 命令链路，需要 `remote_bridge` 已运行；打开真实视频还需要相机视频服务。
"建图/地图"与"系统总览"两张卡片走本机探针 `cerberus_probe_cpp` 的 `ros_probe_cpp`（只监听
127.0.0.1:8095，面板经 `/probe/*` 反代）；探针不在时这两张卡片显示"未连接"，
不影响网页遥控/遥测。各 launch 参数和硬件依赖见对应功能包文档。

ROS 包内部按标准职责组织：C++ 实现放入 `src/`、公共头文件放入
`include/<包名>/`，运行参数和启动文件分别放入 `config/`、`launch/`。
`src/` 下现在全部是 ament_cmake 包（含 C++ 代码的带 `_cpp` 后缀），
不再有 ament_python 包。模型、地图、URDF 和 RViz 文件由各自的功能包管理，
不放入 `build/`、`install/` 或 `log/`。

## 外部依赖

这些依赖有意不复制进工作区：ROS 发行版、硬件驱动/工具链和平台二进制与
Ubuntu、CPU 架构及 RDK X5 / BPU 硬件相关；复制整个系统安装目录既不能保证
可移植，也会破坏系统包管理。

| 依赖 | 用途 | 管理方式 |
|---|---|---|
| ROS 2 Humble、ament、launch、消息包 | 所有 ROS 包 | 在目标系统安装；各 ROS 包依赖写入 `package.xml` |
| Nav2、SLAM Toolbox、robot_localization、RViz、Xacro | 导航、建图和模型 | 在目标 ROS 环境安装；由包清单声明 |
| OpenCV、pyserial、paho-mqtt、PyYAML | 图像处理、串口、监控 | 使用系统包/rosdep 安装；由包清单声明 |
| `teleop_twist_keyboard`、`xdpyinfo` | 根目录遥控与 RViz 显示脚本 | 工作区脚本的可选运行依赖，不属于 ROS 功能包自身 |
| YDLIDAR SDK (`ydlidar_sdk`) | 编译雷达驱动 | 单独安装与所用雷达/架构兼容的 SDK；上游驱动通过 CMake 查找它 |
| RDK X5 TogetheROS（TROS）与 `hobot-dnn`（`libdnn`、`dnn/hb_dnn.h`） | 视觉 BPU 推理 | 在 X5 目标机安装；CMake 通过 `find_path`/`find_library` 定位，可用 `HOBOT_SDK` 指定根目录 |
| 相机、雷达和底盘串口设备 | 运行时硬件 | 由目标设备提供；设备节点通过参数配置 |

视觉包默认在 `src/cerberus_vision_cpp/models/yolo11n.bin` 随包提供模型。该 `.bin`
是面向 RDK X5 BPU（bayes-e）的量化产物，不是通用 CPU 模型；更换硬件或 OE
工具链版本时，需确认模型兼容性。地图文件由建图流程生成并保存在
`src/cerberus_mapping/maps/`。

视觉包默认查找 `/usr/include/dnn/hb_dnn.h` 与 `/usr/lib/libdnn.so`。非默认
安装位置请在构建前设置：

```bash
export HOBOT_SDK=/path/to/hobot-sdk
```

YDLIDAR 驱动源码在工作区内，但其 SDK 仍需单独安装。当前驱动源码树含有本地
修改；不要在未保存这些修改前运行会切换子模块版本的操作。全新克隆仓库时，
先初始化子模块：

```bash
git submodule update --init --recursive
```

## 安装依赖和构建

### 方式一：交叉编译（推荐，在开发机上开发）

不依赖板子的板载 CPU，编译在开发机（WSL2 / x86 Linux）上完成，只把二进制推到板子。
适合日常改 C++ 代码：增量编译几秒，编辑器补全也走同一套头文件。

```bash
git clone https://github.com/zyh13547331/ros2_ws.git ~/cerberus
cd ~/cerberus
./tools/cerberus.sh bootstrap      # 装依赖 → 问一次自己板子的 IP → 拉 sysroot → 建构建树
```

`bootstrap` 只需跑一次，之后日常三条命令：

```bash
./tools/cerberus.sh build [包名]    # x86 原生编译，1~3 秒，快速查语法
./tools/cerberus.sh cross [包名]    # 交叉编译 aarch64，出板上产物
./tools/cerberus.sh install [包名]  # cross + 停栈替换 + 重启
```

不带包名 = 全部 18 个包，colcon 自动按依赖排序。

**板子地址每人不同**（Tailscale IP 不一样），只需配一次：

```bash
./tools/cerberus.sh board set root@<你的板子IP>   # 写入 tools/board.env（不进版本库）
./tools/cerberus.sh board                        # 查看配置 + 连通性
```

其它常用子命令：`doctor`（环境自检）、`status`（板子栈/节点/端口）、
`deploy`（推到板子不重启）、`push`（源码推回板子）、`sync`（从板子拉源码，⚠️覆盖本地）、
`sysroot-add`（从板子补文件进 sysroot）、`size`、`clean`。
完整说明见 [`tools/README-quick.md`](tools/README-quick.md) 与
[`tools/README-dev.md`](tools/README-dev.md)。

工程目录结构：

```
cerberus/
├── src/          17 个 ROS 包（VSCode 打开这个）
├── tools/        cerberus.sh 及交叉编译工具链
├── sysroot/      aarch64 目标根文件系统（从自己板子拉，不进版本库）
└── build/        编译产物（native = x86, cross = aarch64，不进版本库）
```

> 所有脚本都从自身位置反推工程根，**不含硬编码绝对路径**——工程可放在任意路径、
> 任意用户名下，换机器不需要修改任何文件。

### 方式二：板子上原生编译

在本机（板子）上直接构建，需要 RDK X5 的 TROS/hobot-dnn 已安装。

首次在一台已配置 ROS 2 Humble 的系统上使用时，初始化 rosdep（若尚未初始化）
并安装包清单可解析的依赖：

```bash
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
```

`rosdep` 不会安装 RDK X5 的 TROS/hobot-dnn 或所有厂商提供的 YDLIDAR SDK；这些
硬件相关依赖需按上一节单独安装。然后构建并加载工作区：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash   # X5 必须：视觉包要 find dnn/hb_dnn.h + libdnn
colcon build --symlink-install
source install/setup.bash
```

> **两个反复踩的坑：**
> 1. `colcon build` 前必须先 `source /opt/ros/humble/setup.bash`，否则报
>    `ModuleNotFoundError: No module named 'ament_package'`（`ament_package` 在
>    `/opt/ros/humble/lib/python3.10/site-packages`，只有 source 后才进 PYTHONPATH）。
>    非交互 shell 不读 `~/.bashrc`，所以脚本/systemd 里要显式 source。
> 2. 工作区从别的机器/路径拷过来时，`build/`、`install/` 里的 `CMakeCache.txt`
>    写死了旧绝对路径，会冒出一堆诡异错误。换路径后先 `rm -rf build install log`
>    再全量构建。

整机启动示例（手动、前台，调试用）：

```bash
ros2 launch cerberus_bringup_cpp bringup.launch.py
```

> **车上正常运行不需要手动启动**：`cerberus-stack`（整机定位导航栈）、
> `cerberus-panel`（网页控制台）、`cerberus-probe`（建图探针）已注册为 systemd
> 开机自启。`colcon build` 后让栈用新产物：`sudo systemctl restart cerberus-stack`。
> 安装/卸载自启：`sudo bash TOOLS/migrate_x5/install_autostart.sh`（参数在
> `/etc/default/cerberus`，日志在 `/var/log/cerberus/`）。建图直接在网页
> `http://<车IP>:8080` 点"开始建图"，无需命令行。

## 底盘传感器与电源

`cerberus_chassis_cpp` 解析 STM32 上行遥测帧后对外发布 `/odom`、`/imu`、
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
`x5_protocol.py`；`TOOLS/x5_protocol.py` 是同内容副本（`TOOLS/bench/` 下的
底盘台架从那里 import）。两份协议定义须保持同步。STM32 固件工程不在此工作区中；串口联调前需确认
固件与上位机协议一致。工具内置离线黄金帧自检：

```bash
python3 -B rdk_x5_comm.py --selftest
```
