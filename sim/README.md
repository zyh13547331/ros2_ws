# Cerberus 仿真（Gazebo Classic 11 / ROS 2 Humble，x86 本机）

在**开发机（WSL Ubuntu 22.04，x86）**上用 Gazebo 拉起一台虚拟实体，把
「感知 → 定位 → 导航 → 任务」这条算法链完整跑一遍，用于补实验/对比/回归。
**不动 `src/` 下任何 ROS 包**，所有仿真资产集中在 `sim/`。

> 车上跑的、实机验证过的仍是 `src/` 里的包；仿真产物不能替代实车验收
> （尤其底盘抖振、电机死区、BPU 推理这些仿真复现不了，见「已知局限」）。

## 目录

```
sim/
├── README.md            # 本文件
├── world/               # 场地 .world（默认公寓 cerberus_sim_apartment.world；旧空场保留）
├── models/              # 仿真专用模型（person_sim/person_ghost 等）
├── urdf/                # 仿真插件片段（gazebo 标签）+ 纯 visual 外观装饰，xacro 引用原 URDF，不改原文件
├── vendor/              # 仿真专用 paho-mqtt 最小兼容层（给 TOOLS/web/panel.py 用）
├── config/              # mock_cloud_rules.yaml、firmware.yaml 等仿真配置
├── cerberus_sim/        # ament_python 包：相机桥/目标/检测/语音/固件/odom_tf 等节点
├── vision_ext/          # ament_cmake 包：编译真实 byte_tracker / semantic_projection
├── launch/              # robot / sim / full 启动入口
├── scripts/             # 自动化用例与 full_regression.py
└── logs/                # 运行日志、rosbag（gitignore，不入库）
```

## 环境现状与前置

| 项 | 状态 |
|---|---|
| Gazebo Classic 11（`gzserver`/`gzclient`） | ✅ 已装（`/usr/share/gazebo-11`，132M 模型缓存 `~/.gazebo`） |
| `gazebo_ros` + `gazebo_plugins`（含 `libgazebo_ros_diff_drive.so`） | ✅ 已装 |
| ROS 2 Humble：`nav2_bringup`、`slam_toolbox`、`rviz2`、`xacro`、`robot_state_publisher` | ✅ 已装 |
| `cerberus_*` 的 **x86 原生构建** `build/native/install/` | ✅ 已编好（17 个包） |
| `robot_localization`（EKF） | ❌ **本机没装**；仿真不启用 EKF：`odom→base_footprint` 由 `gazebo_ros_p3d`（真实位姿）+ `odom_tf` 节点发 |
| 板子 `board-lan`（192.168.137.9） | 不可达，仿真不依赖板子 |

## 资源占用（实测/估算）

| 项 | 数值 |
|---|---|
| 内存 | `gzserver` 1.5~3G；无头模式 + ROS 栈合计 **3~6G**；加上 `gzclient` 再 +1~2G |
| 本机内存 | 15G 总量，空闲约 11G → 富余 |
| 磁盘 | 仿真资产 < 5M；`~/.gazebo` 缓存 1.2G（已存在）；rosbag 30~100M/分钟（按需录，默认不录） |
| 现有 `build/` | 929M，仿真不重编，直接用 |
| 总盘 | 918G 空闲，无压力 |

建议**无头跑**（不开 `gzclient`），用 rviz 或话题看结果；需要 GUI 时再开。

## 仿真与实机的差异（先看，别踩）

| 实机 | 仿真替代 | 说明 |
|---|---|---|
| `cerberus_chassis_cpp`（串口 STM32） | `gazebo_ros_diff_drive`（只做 cmd_vel→轮关节）+ `gazebo_ros_p3d` + `odom_tf`（真实位姿→`/odom`、`odom→base_footprint`） | 本机 diff_drive 自带 odom 不可信（见「已知坑」），已关闭其 odom 发布；话题/frame 与原车对齐 |
| `ydlidar_ros2_driver`（串口） | `gazebo_ros_ray_sensor` 发 `/scan` | frame 必须 `laser_frame`，和 URDF 对上 |
| `ros2_astra_camera`（USB） | `gazebo_ros_camera` + depth | 只做「有深度数据」层面验证，不做标定 |
| `cerberus_vision_cpp`（RDK X5 **BPU**） | `sim_detector` 用真值近似检测框 + 真实 `byte_tracker` / `semantic_projection` | BPU 推理本身无法在 x86 复现；`sim/vision_ext` 只复用真实跟踪/投影算法 |
| `cerberus_voice_cpp` / `cloud` / `monitor` / `probe` | 文本语音替身 + 真实 `cloud_gateway` / `monitor_node` / `remote_bridge` / `ros_probe_cpp --read-only` | 无 ALSA/云端时用本地 mock 云端与最小 MQTT broker 替代 |
| 底盘固件：死区/dither/堵转/PID | `sim_chassis_firmware` 行为模型 + pty | 只是固件近似（见下文参数表），**不得用于实车调参** |

**核心结论**：仿真能验证的是「算法链路在虚拟场地里能不能闭环」
（建图、定位、导航、探索、跟随发点、任务模式切换），
**不能**验证底盘抖振/电机特性、BPU 视觉、真实传感器噪声。

## 构建 sim 包（首次或改过 sim/ 后）

`cerberus_sim` 是 `ament_python` 包，`sim/vision_ext` 是独立 ament_cmake
（编译真实 `byte_tracker_node` / `semantic_projection_node`），一起装到
`build/sim/install`（不碰 `build/native`）：

```bash
cd /home/yuhao9/cerberus
source /opt/ros/humble/setup.bash
source build/native/install/setup.bash   # 原 17 包的 x86 原生构建
colcon build --base-paths sim sim/vision_ext --build-base build/sim \
  --install-base build/sim/install --merge-install
```

`setup.py` 里装了 launch/world/urdf/config/models 和全部 console_script
（`odom_tf`、`sim_camera_bridge`、`sim_target_driver`、`sim_detector`、
`mock_cloud_server`、`sim_voice_text`、`mini_mqtt_broker`、
`sim_chassis_firmware`；`setup.cfg` 把脚本装到 `lib/cerberus_sim/`）。
注意 merge-install 下没有 `bin/`，launch 里 `ExecuteProcess` 启动
`mock_cloud_server` / `mini_mqtt_broker` 使用 `lib/cerberus_sim/` 绝对路径。

## 启动（实测命令）

```bash
cd /home/yuhao9/cerberus
source /opt/ros/humble/setup.bash
source build/native/install/setup.bash
source build/sim/install/setup.bash

# 第一阶段：仅 Gazebo + 机器人 + TF / 建图 + Nav2
ros2 launch cerberus_sim robot.launch.py
ros2 launch cerberus_sim sim.launch.py use_slam:=true use_nav:=true

# 第二阶段默认全链路（无头）：机器人+SLAM+Nav2+任务+视觉+语音/云+视频+
# MQTT+monitor+bridge+probe+虚拟底盘固件+chassis_driver
ros2 launch cerberus_sim full.launch.py
```

`full.launch.py` 默认值（全部可命令行覆盖）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `use_slam` / `use_nav` / `use_task` | `true` | SLAM、Nav2、任务层（`task_mode=idle`、`follow_force_nav2=false`） |
| `use_vision` | `true` | `sim_detector` + 真实 `byte_tracker_node` / `semantic_projection_node` |
| `use_person` / `person_x` / `person_y` / `person_ghost` | `false` / `1.5` / `0.0` / `false` | 按需生成行人模型（默认不生成） |
| `use_voice_sim` / `use_cloud` / `use_mock_cloud` | `true` | 文本语音替身、真实 `cloud_gateway_node`、本地 mock 云端 |
| `use_video` | `true` | 真实 `mjpeg_relay`（`127.0.0.1:8090`） |
| `use_monitor` / `use_mqtt_broker` | `true` | 真实 `monitor_node` / `remote_bridge` / 本地 `mini_mqtt_broker` |
| `use_probe` | `true` | 真实 `ros_probe_cpp --read-only`（`127.0.0.1:8095`） |
| `use_chassis_driver` | `true` | 虚拟固件 + 真实 `chassis_driver` 闭环 |
| `odom_source` | `ground_truth` | `ground_truth`：p3d 真值发 `/odom` + `odom_tf`，SLAM/Nav2/遥测都用它，`chassis_driver` 只把轮式里程计发到 `/wheel_odom`（不发 TF）；`wheel`：旧行为，`chassis_driver` 的 `/odom` + TF 给 SLAM/Nav2 用（验证底盘里程计链路） |
| `firmware_model` | `ideal` | `ideal` / `physical` |
| `driver_compensation` | `''` | 空=自动（ideal→false，physical→true）；也可显式 true/false |
| `firmware_stall` | `''` | `''` / `left` / `right` / `both`（堵转注入：编码器上报 0） |
| `gui` / `world` / `z` / `use_sim_time` | `false` / 默认公寓 / `0.02` / `true` | `world:=.../cerberus_sim_room.world` 可切回旧空场地 |
| `log_dir` | `/home/yuhao9/cerberus/sim/logs` | mock/MQTT 日志目录 |

单独跑某些子链路时把对应开关设 `false`（例如仅第一阶段建图导航用
`sim.launch.py`；验证导航不受底盘影响时 `use_chassis_driver:=false`）。

### 默认公寓场景（10m × 7m）

`sim/world/cerberus_sim_apartment.world` 由 `sim/scripts/gen_apartment_world.py`
生成（纯标准库，改布局后重跑并跑 `test_apartment_world.py` 校验净空），
`robot.launch.py` / `sim.launch.py` / `full.launch.py` 默认都加载它：

- 外框 x∈[-5,5]、y∈[-3.5,3.5]，外墙厚 0.12 高 2.2 **不封顶**（便于 Gazebo 俯视）；
  原点在客厅↔厨房门洞中心，车出生点 `(0,0)` 朝 `+x`。
- 四个房间：客厅（西南）、厨房/餐厅（东南）、卧室（西北）、卫生间（东北）。
- 门洞：客厅↔厨房 x=0.9、y∈[-0.6,0.6]（宽 1.2m）；卧室门 y=1.3、
  x∈[-2.5,-1.5]（宽 1.0m）；卫生间门 y=1.3、x∈[2.3,3.3]（宽 1.0m）。
- 家具/电器全部 static（沙发、茶几、电视柜、餐桌椅、橱柜、冰箱、床、衣柜、
  马桶、洗手台、淋浴间、洗衣机等）；地板与地毯仅 visual 无碰撞；只用全局
  `sun`（不加室内点光源，避免画面过白和 WSL 软件渲染更慢）。
- 仿真车外观：`sim/urdf/cerberus_sim_appearance.xacro` 往 `base_link` 挂 fixed
  纯 visual 装饰（侧裙/保险杠/顶盖饰条/雷达底座罩/相机框/灯条），无 collision、
  不改原 URDF 的惯性/碰撞/传感器位姿。
- 切回旧空场地：任意启动命令加
  `world:=$PWD/sim/world/cerberus_sim_room.world`（旧 world 仍随包安装、
  未删除）。

### 端口与日志

| 组件 | 地址/文件 | 说明 |
|---|---|---|
| 板端 Web 控制台（原样复用） | `http://127.0.0.1:8080/`（`/m` 手机版） | `sim/scripts/sim_panel.py` 包装只读的 `TOOLS/web/panel.py` + `TOOLS/web/ui`；默认无登录/无 Basic Auth |
| 新手网页控制台 | `http://127.0.0.1:8765/` | `sim_console.py`（语音/一键演示，标准库+rclpy） |
| mock 云端 | `http://127.0.0.1:8300`（`/health`、`/chat`、`/ask`） | 日志 `sim/logs/mock_cloud_requests.jsonl`；规则在 `sim/config/mock_cloud_rules.yaml` |
| MQTT broker | `127.0.0.1:1883` | 匿名，QoS0/1，`+`/`#` 通配；日志 `sim/logs/mqtt_broker.jsonl` |
| 视频 relay | `http://127.0.0.1:8090`（`/health`、`/snapshot`、`/stream`） | 输入 `/camera/color/image_raw` |
| probe | `http://127.0.0.1:8095` | 只读：`POST /modules` 返回 403；`/health` `/status` `/pose` `/scan.json` `/system` `/modules` `/map/meta` `/map.png` `/poi.json` |
| 底盘虚拟串口 | `/tmp/cerberus_chassis_pty` → pty 从端 | 由 `sim_chassis_firmware` 建/重建，`cleanup_sim.sh` 删除 |

### 可视化演示 / 一键启动（不敲 ROS 命令）

一键启动 Gazebo GUI + 全链路节点 + **板端 Web 控制台（8080，原样复用）**
+ 新手网页控制台（8765），并自动打开浏览器到 8080：

```bash
cd /home/yuhao9/cerberus
bash sim/scripts/run_demo.sh          # 加 --no-gui 可不开 Gazebo 窗口
```

按 `Ctrl+C` 自动停止并清理全部仿真进程；日志写 `sim/logs/demo_launch.log`、
`sim/logs/sim_panel.log` 与 `sim/logs/sim_console.log`。

板端控制台也可在仿真已启动时单独起（`TOOLS/` 一字不改，靠
`sim/vendor/paho` 兼容层提供 `paho-mqtt`，默认参数
`--broker 127.0.0.1 --broker-port 1883 --device cerberus_01 --prefix cerberus
--probe http://127.0.0.1:8095 --port 8080`，额外参数追加在后覆盖）：

```bash
source /opt/ros/humble/setup.bash
source build/native/install/setup.bash
source build/sim/install/setup.bash
export ROS_DOMAIN_ID=0
/usr/bin/python3 sim/scripts/sim_panel.py
```

浏览器打开 `http://127.0.0.1:8080/`（手机版 `/m`）：

- 实时摄像头视频、SLAM 地图、模式切换（待机/遥控/跟随/航点）、急停/解除、
  方向遥控、输入坐标或点地图下发 `nav.goto_indoor` 导航（走 `remote_bridge`→Nav2）。
- 默认关闭 Basic Auth、无登录页；探针/视频暂时不可用时代理返回 502，页面仍可开。
- 仿真不可用（页面仍显示但功能不可用，属预期）：OTA 入口（**切勿在仿真里点 OTA**）、
  4G/信号与 systemd 栈健康、配置写入、POI 管理、地图保存/加载、建图启停。
  导航只用实时 SLAM 建出的地图，不预置地图/POI。

新手控制台单独起（仿真已启动时）：

```bash
source /opt/ros/humble/setup.bash
source build/native/install/setup.bash
source build/sim/install/setup.bash
export ROS_DOMAIN_ID=0
/usr/bin/python3 sim/scripts/sim_console.py
```

浏览器打开 `http://127.0.0.1:8765/`：

- 新手三步引导；按住方向按钮（或键盘方向键 / WASD）开车，松手即停，自动切 `teleop`；可调速度、点“自动走一圈”。
- 一键切模式（待机/遥控/跟随/航点）、触发/解除急停，页面右下角常驻红色急停按钮。
- 导航到目标点（x/y 输入或快捷目标；需等 Nav2 就绪，GUI 下导航较慢）。
- 语音/云端对话气泡（发文字到 `/sim/voice_input`，显示 `/cerberus/voice/reply` 回复）。
- 实时摄像头画面、SLAM 地图、视频/探针/mock 云端健康状态、模式/位姿/速度/急停状态。
- 只依赖标准库 + rclpy（不需要 paho），不修改 `src/`；访问本机 HTTP 时绕过系统代理。

mock 云端规则：`进入跟随` → `mode.set follow`；`停下` → `mode.set idle`；
`触发回退` → `/chat` 返回 404 并回退 `/ask`；其余默认回“收到”。
`cloud_gateway` 用 `tts_engine:=none`（无 TTS 引擎只发文本 reply）。

### 虚拟底盘固件参数（仅仿真近似，禁止用于实车调参）

配置在 `sim/config/firmware.yaml`：

| 字段 | ideal | physical |
|---|---|---|
| `deadband_mmps` | 0 | 80 |
| `accel_mmps2` / `decel_mmps2` | 500 / 1000 | 500 / 1000 |
| `pivot_scale` / `max_wheel_mmps` | 0.5 / 500 | 0.5 / 500 |
| `link_timeout_ms` / `default_ttl_10ms` | 500 / 20 | 500 / 20 |
| `noise_mmps` | 0 | 15 |
| `odom_scale` | 1.0 | 1.04 |
| `stall_left` / `stall_right` | false | false（由 `firmware_stall` 覆盖） |

`driver_compensation=false` 时覆盖 `chassis_driver` 参数
`wheel_deadband_mmps=0`、`wheel_deadband_floor_mmps=0`、
`wheel_dither_enabled=false`、`deadband_online_enabled=false`；
`true` 时保留 `src/cerberus_chassis_cpp/config/params.yaml` 的默认
110 / 20 / true / true。两档对照用于验证「驱动死区补偿 + 固件死区」的
低速通过性，不代表实车标定。

启动后约 30~50s Nav2 生命周期才全部 active，之后发目标点：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 2.2, y: 0.3}, orientation: {w: 1.0}}}}"
```

停掉全部仿真进程（WSL 上 gzserver 偶尔不退，测试前先跑）：

```bash
bash sim/scripts/cleanup_sim.sh
```

## 自动化用例（已实测通过）

```bash
source /opt/ros/humble/setup.bash
source build/native/install/setup.bash
source build/sim/install/setup.bash

python3 sim/scripts/sim_smoke.py      # 冒烟：/odom /scan /imu /tf + cmd_vel 真能走
python3 sim/scripts/sim_nav_test.py   # 全链路：SLAM + Nav2 依次跑 3 个目标点
```

2026-12-28 实测结果：

- `sim_smoke.py`：PASS，`/odom` 约 28Hz（p3d 配 30Hz，由 `odom_tf` 补 TF），
  cmd_vel=0.20m/s 发 2s 车前进约 0.39m，`odom` 位姿与 `gz model --pose` 一致。
- `sim_nav_test.py`（公寓场景目标 `(2.2,0.3)` → `(-1.6,-0.4)` → `(-2.0,2.3)`，
  穿过 1.2m 客厅↔厨房门洞与 1.0m 卧室门洞）：3/3 PASS，到位误差
  ≤0.15m / 航向误差约 0.10~0.13rad（多次运行 17~90s/点）；
  结果 JSON 在 `sim/logs/nav_test_result.json`，启动日志在 `sim/logs/nav_test_launch.log`。
  （旧 6×6 空场地目标点已替换，切回旧 world 时如需旧目标需自行改 `GOALS`。）

### 第二阶段用例清单（`sim/scripts/`）

| 用例 | 验证内容 |
|---|---|
| `test_robot_launch_args.py` | 参数化 robot.launch 的 odom/cmd_vel/IMU/TF 开关（默认 case 在公寓出生点直行） |
| `test_apartment_world.py` | 公寓 world 生成脚本与磁盘一致、墙体/家具/门洞宽度、出生点/通道/目标点净空、三个 launch 默认世界 |
| `test_robot_appearance.py` | 外观装饰 xacro 仅 visual/fixed 挂 base_link，xacro 展开后碰撞 link 集合不变 |
| `test_camera_bridge.py` | Gazebo 深度 32FC1 → bridge 16UC1 `/camera/depth/image_raw`、`camera_optical_frame` |
| `test_full_task_smoke.py` | full.launch 骨架、任务模式服务、`/cmd_vel` 经 mode_manager 转发 |
| `test_vision_ext.py` | 编译的真实 `byte_tracker_node` / `semantic_projection_node` |
| `test_detector.py` | `sim_detector` 检测框、行人移动、无目标误检 |
| `test_follow_chain.py` | 真实 `follow_person` 跟随闭环（距离/语义障碍/停车） |
| `test_mock_cloud_server.py` | mock 云端 `/health` `/chat` `/ask` 404 回退/规则/日志/SIGTERM |
| `test_voice_cloud.py` | `sim_voice_text` 本地关键词 + 真实云网关 + mock 云端 + 动作/回退 |
| `test_video_relay.py` | 真实 `mjpeg_relay` HTTP `/health` `/snapshot` 与端口释放 |
| `test_mini_mqtt_broker.py` | 最小 MQTT 3.1.1 broker 分片 CONNECT/订阅/通配/日志/SIGTERM |
| `test_remote_mqtt.py` | 真实 monitor/remote_bridge 经 broker 遥测、模式、teleop 位移、畸形 JSON 容错 |
| `test_paho_shim.py` | `sim/vendor/paho` 兼容层：连接/订阅/发布/QoS1 分片+PUBACK/PING/断线回调/daemon 线程 |
| `test_sim_panel.py` | 板端 8080 包装：首页/静态/状态/视频/地图/模式/遥控/急停锁存/导航到点/探针不可用降级 |
| `test_probe_http.py` | 真实 `ros_probe_cpp --read-only` 所有 GET 接口与 POST 403、地图 PNG |
| `test_firmware_model.py` | 固件模型单测（斜坡/限幅/转向/TTL/急停/死区/反向/比例/堵转/CRC）+ pty 进程冒烟 |
| `test_chassis_closed_loop.py` | 真实 `chassis_driver` + 虚拟固件 + Gazebo 四子用例（ideal/原地转向里程计一致/死区/里程计误差/堵转） |

统一回归入口（逐项前后调用 `cleanup_sim.sh`，结果写
`sim/logs/full_regression_result.json`）：

```bash
ROS_DOMAIN_ID=0 /usr/bin/python3 sim/scripts/full_regression.py            # 全部（含 nav）
ROS_DOMAIN_ID=0 /usr/bin/python3 sim/scripts/full_regression.py --skip-nav # 跳过 nav
ROS_DOMAIN_ID=0 /usr/bin/python3 sim/scripts/full_regression.py \
  --only test_probe_http,test_video_relay                                 # 只跑指定用例
```

> `--only` 传入未列出的用例名会报错并返回非零，不会出现 `0/0 PASS`。
> `cleanup_sim.sh` 的 `pkill -f` 已排除自身及祖先进程，避免
> `--only test_mock_cloud_server,...` 时匹配到调用它的 shell/runner 命令行。
> 自主探索（`cerberus_explore_cpp/explore.launch.py`：frontier_explorer + explore_bridge）
> 本阶段未纳入自动验收；如需探索功能仍复用真实 launch
> 参数/节点单独开启，但不作为本阶段 PASS/FAIL 门槛。

第二阶段实测（2026-12-28）：

- `full_regression.py --skip-nav`（公寓场景 + 板端 UI）：19/19 PASS（约 486s），
  含新增 `test_apartment_world.py`、`test_robot_appearance.py`、`test_paho_shim.py`、
  `test_sim_panel.py`；结果在 `sim/logs/full_regression_result.json`。
- `sim_nav_test.py` 单独运行（公寓场景）：3 个目标点全部 PASS，
  结果在 `sim/logs/nav_test_result.json`。
- `run_demo.sh`（Gazebo GUI）实测：8080 首页/`/m`/静态资源 200、MQTT 遥测、
  `/probe/map/meta` `has_map`、`/cam` `multipart/x-mixed-replace`、模式切 teleop、
  遥控位移 0.17m、急停锁存后遥控位移 0、解除急停、`nav.goto_indoor (-1.6,-0.4)`
  到点（`d=0.313`）；8765 首页正常、语音发“你好”收到“收到”回复；
  Ctrl+C/终止后 8080/8765/8090/8095/1883/8300 全部释放，无残留进程。
- `test_chassis_closed_loop.py`：ideal 闭环 odom/imu 约 10Hz、GT 约 28Hz，
  0.2m/s×2s 位移约 0.36m（odom 与 GT 位置差 <0.01m）；原地转向 0.7rad/s×1.5s
  航向误差约 0.01rad、位置误差约 0.07m；physical 死区
  0.025m/s 不补偿不动、补偿后 4s 位移 >0.04m；physical 里程计/真值位移比
  约 1.035；堵转 GT 位移 >0.25m 而 `/odom` 位移 0。

## 已知坑（都踩过）

| 现象 | 根因 | 处理 |
|---|---|---|
| 车不动或轮子转、车体不乱走，`/odom` 却一直涨 | 本机 `libgazebo_ros_diff_drive.so` 的 odom 无论 `odometry_source=0/1` 都按 `cmd_vel` 硬积分 | 关掉它的 `publish_odom`/`publish_odom_tf`；改用 `gazebo_ros_p3d` 读真实位姿发 `/odom`，`odom_tf` 节点订阅 `/odom` 发 TF |
| 车被履带「蹭」住推不动 | 原 URDF 履带碰撞盒底边在 z=0，与仿真轮同时接地且默认摩擦大 | 履带碰撞 `mu=0.01`（只承重），两个 sim 轮 `mu=1.5` |
| `/odom` 没发布 / `odom_from_gz` 被 `--ros-args` 参数杀死 | 直接给脚本传 argparse 时没剔除 ROS 参数 | 已删掉该脚本，改为 p3d 插件 + `odom_tf` 节点（标准 rclpy 节点） |
| `ros2 launch` 说找不到 `odom_tf` | ament_python 脚本默认装到 `bin/`，ROS 只在 `lib/<pkg>/` 找 | `sim/setup.cfg` 加 `install_scripts=$base/lib/cerberus_sim` |
| `[sim_p3d] <frame_name> [odom] does not exist` 警告 | Gazebo 里没有名为 `odom` 的 link | 可忽略；p3d 仍发 `/odom` 且数据与 `gz model --pose` 一致 |
| `gz model --pose` 卡死/无输出，`/clock` 或节点卡住 | 之前有多个残留 gzserver/odom 进程同时跑，或 `gz model` 在 gzserver 刚起时反复调用 | 先 `bash sim/scripts/cleanup_sim.sh` 再单实例启动；p3d 后不再需要反复调用 `gz model` |
| `ros2 topic pub` 后台残留把车开跑 | 手动测试时 `timeout` 没杀干净，`diff_drive` 又没有 cmd_vel 超时 | 测试脚本发完速度补发零速；用 `cleanup_sim.sh` 清 `ros2 topic pub` |
| Nav2 目标刚启动就被 rejected | `navigate_to_pose` action server 在 configure 阶段就存在，但节点还没 active | 等 lifecycle 节点全部 state=3 再发（`sim_nav_test.py` 已做） |
| `controller_server: Control loop missed its desired rate of 6Hz`、偶发 `Failed to make progress` | WSL 上 gzserver + SLAM + Nav2 同跑 CPU 吃紧，控制循环偶尔超时 | 一般仍能到点（实测 3/3 成功）；要更稳可减少并行负载或放宽 `progress_checker.movement_time_allowance` |
| 不同终端互相看不到节点 | 环境里 `ROS_DOMAIN_ID` 被覆盖（曾出现 domain 0 和 7 两个 daemon） | 统一 `export ROS_DOMAIN_ID=0`；脚本里默认用 0 |
| 在 shell 里 `pkill -f` 把自己杀了 | pattern 命中了当前 `bash -lc` 命令行 | `cleanup_sim.sh` 已排除自身及祖先进程；仍建议用脚本而非手写 `pkill -f` |
| 相机深度点云/深度图在 RViz 里不显示或 frame 报错 | Gazebo 原始深度是 32FC1 且 frame 为 `camera_link` | `sim_camera_bridge` 转 16UC1 并统一发 `camera_optical_frame`（静态 TF rpy=(-π/2,0,-π/2)） |
| 虚拟底盘 `/tmp/cerberus_chassis_pty` 不存在或读不到帧 | 固件未起/残留 pty / 从端关闭后 master 写入 EIO | 固件自动重建 pty+symlink 且不退出；测试/清理用 `cleanup_sim.sh` 删除软链；启动顺序为固件先起、driver 延迟 2s |
| `driver_compensation=true` 低速仍不动 | 驱动死区补偿（110mm/s 抖动）与固件 `physical` 死区（80mm/s）两档同时作用 | 用 `test_chassis_closed_loop.py` B 子用例对照；仅仿真验证，实车须按车重标定 |
| 转完弯后 `/odom` 位移/位置和真值偏差大 | `gazebo_ros_p3d` 的 `twist` 是世界系速度，固件直接当车体前向速度算编码器 | `sim_chassis_firmware` 用航向把世界速度投到车体前向；新增 A 子用例原地转向断言（航向误差 <0.15rad、位置误差 <0.25m） |
| 本机无 mosquitto / paho / ffmpeg / aplay / edge-tts / supervision | 不依赖 root/apt，这些组件未安装 | 用 `mini_mqtt_broker`、`mock_cloud_server`、`sim_voice_text`（`tts_engine:=none`）、真实 `mjpeg_relay` 替代；不要引入外部依赖 |
| probe 只读接口在仿真里 `overall=down` | `ros_probe_cpp` 检查 systemd 栈 `cerberus-stack.service` 与真实硬件话题 | 仿真只验证 HTTP 路由/JSON/PNG/只读拒绝；不要据此判断实车健康看板 |
| 板端 8080 页面打不开视频/状态，或 panel 内部请求被代理劫持 | 本机有 `http_proxy/https_proxy`，`panel.py` 内部 `urllib` 直连 127.0.0.1 会被代理接管 | `sim_panel.py` 已把 `127.0.0.1,localhost` 追加进 `no_proxy/NO_PROXY`；手动单独跑 panel 或测试时也带 `NO_PROXY=* no_proxy=*` |
| 板端 UI 显示缺 4G/systemd、POI/地图保存/建图启停/配置写入不可用，或页面有 OTA 按钮 | 原样复用 `TOOLS/web`，仿真没有对应业务/硬件接口 | 这些按“仿真不可用”记录，不改 `TOOLS/`；**不要在仿真里点 OTA** |
| `sim_panel.py` 起不来 `ModuleNotFoundError: paho` | 未把 `sim/vendor` 加到 `sys.path` | 用 `sim/scripts/sim_panel.py`（已内置）；单独 import 时 `sys.path.insert(0, 'sim/vendor')` |
| 新公寓家具挡住旧测试路径 | 旧 `sim_nav_test.py` 目标点是按 6×6 空场地写的 | 目标点已改为公寓三点；改布局后先跑 `test_apartment_world.py` 验净空与折线 |
| GUI 下 SLAM 地图重叠/发散，`/odom` 比 Gazebo 实际位置多走 | 全链路默认曾用 `chassis_driver` 轮式里程计发 `odom→base_footprint`；它按墙上时钟积分，GUI 软件渲染实时率 <1 时积分偏大，且 `slam_toolbox` 会丢时间戳过期的 scan | 默认 `odom_source=ground_truth` 改用 p3d 真值；要验证轮式里程计链路时传 `odom_source:=wheel`（`test_chassis_closed_loop.py` 已显式选 wheel） |

## 已知局限（写死在这，避免以后误判）

- 仿真不验证真实底盘固件/电机 PID/抖振电流特性；`sim_chassis_firmware`
  只是协议级行为近似，**所有参数与结论不得用于实车调参**。
- BPU 视觉推理无法在 x86 运行；`sim_detector` 用 Gazebo 真值近似检测，
  只验证跟踪/投影/任务链条，不验证真实模型精度。
- 语音无真实麦克风/ASR/TTS（`sim_voice_text` 文本替身、`tts_engine:=none`），
  云端走本机 mock 服务，MQTT 走最小匿名 broker（不支持 QoS2/TLS/认证）。
- probe 的健康看板/systemd 栈/真实硬件状态在仿真中不代表实机；
  自动验收只覆盖 HTTP 路由结构与只读拒绝。
- 自主探索（`cerberus_explore_cpp/explore.launch.py`）未纳入本阶段自动验收；仅保留真实 launch
  参数可选开启。
- 固件模型的斜坡/TTL/失联超时按墙上时钟（`time.monotonic()`）步进，仿真
  实时率明显低于 1 时与 Gazebo 仿真时间会有偏差；只影响近似模型定性验证。
- `physical` 死区只作用于目标轮速；从 0 斜坡到 >80mm/s 的过渡段仍会输出
  死区内的速度值，是行为近似而非真实电机死区模型。
- `use_chassis_driver:=true` 且 `use_task:=false` 时 `chassis_driver` 直接订阅
  `/cmd_vel`；开启任务层时则经 `mode_manager` 的 `cmd_vel_mux`，此时
  teleop/云端下发的模式切换也依赖任务层。
- 板端 Web UI（`TOOLS/web/panel.py` + `TOOLS/web/ui`）在仿真里只验证了
  首页/静态资源、MQTT 遥测、模式/遥控/急停、视频代理、地图/位姿探针、导航下发与到点；
  登录（默认关闭 Basic Auth）、OTA、4G、systemd、POI、地图保存/加载、配置写入、
  建图启停等在仿真中不可用或未纳入验收，不修改 `TOOLS/`。
- 场景新 `cerberus_sim_apartment.world` 中地板/地毯仅作视觉示意，车辆物理仍只由
  原 URDF 履带/轮碰撞盒与墙体/家具静态碰撞体决定；旧空场地保留为可选。
- `~/.gazebo/log` 会累积，脚本里关掉或定时清。
