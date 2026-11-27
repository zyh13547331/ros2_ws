# 全量迁移到 RDK X5（一次性搬完）

目标：把当前 Orange Pi AI Pro 8T 上的整套软件栈**整体搬到 X5**，X5 成为唯一运行平台，不再保留双平台兼容。

---

## 0. 一句话说清工作量

| 类别 | 包数 | 处理 |
|---|---|---|
| 原样搬（不改一行代码） | 10 | `cerberus_msgs` `cerberus_description` `cerberus_chassis` `cerberus_mapping` `cerberus_navigation` `cerberus_task` `cerberus_monitor` `cerberus_bringup_cpp` `ros2_astra_camera` `ydlidar_ros2_driver` |

> 表中是**迁移当时**的包名。之后 `cerberus_chassis` / `cerberus_task` /
> `cerberus_monitor` 已移植为 C++（现名 `*_cpp`，旧包骨架归档到
> `_archive/python_pkg_skeletons/`），`cerberus_bringup` 也改为 ament_cmake。
| 改配置值 | 4 个文件 | 串口名、雷达设备名、broker IP、启动延迟 |
| **重写** | 1 | `cerberus_vision_cpp`（Ascend ACL/DVPP → Horizon BPU） |

> 视觉之外没有任何"移植工作"，只有"装系统 + 装依赖 + 改 4 个值 + 重新编译"。

---

## 1. 三个必须先解决的阻塞项

### 1.1 源模型：已解决（走 rdk_model_zoo 官方制品）

原 `yolov5s.om` 是 Ascend 编译产物，无法反编译，本地也没有 `.onnx`/`.pt`。
**已确认权重从未微调**，所以直接用 D-Robotics 官方已量化的 X5 `.bin`，
不需要校准集、不需要 WSL2 转换。

- [x] 模型选型：**yolo11n**（mAP 高于 yolov5s、参数少 60%、X5 上更快；
      若远距离/遮挡 person 召回不足，换 `yolo11s_detect_bayese_640x640_nv12.bin`，
      同 runtime 只换文件）
- [x] 已下载 `yolo11n_detect_bayese_640x640_nv12.bin`（3.48MB，官方 200 张
      COCO train2017 max-percentile 校准）到 `src/cerberus_vision_cpp/models/`，
      板上重命名为 `yolo11n.bin`
- [ ] 真实场景精度对比（验收项 8）：官方校准集是 COCO 通用场景，
      需实测室内 person 召回；掉点明显才回退到"本地校准图 + hb_mapper 自转"

> 注意：官方历史制品发布 SHA-256 为 null，板上实测 digest 为
> `a1ec309341be82699d6f89d6c83f83cb8b26955bc3a4f430e6b3cfe12db28392`。
> Ultralytics 权重许可为 AGPL-3.0，商用交付前确认许可合规。

### 1.2 Astra 深度流：已解决（2026-11-21）

**现象**：`x5` 上 `ros2 launch astra_camera astro_pro_plus.launch.xml` 一直刷
`Waiting for device connection...`，日志 `Found 0 devices`，彩色/深度话题都不出。

**排查结论**（USB 层与内核均正常，问题在 OpenNI2）：

- `lsusb` 能看到 `2bc5:060f ORBBEC Depth Sensor`（深度）与 `2bc5:050f`（彩色）；
  `libusb` 自测可正常 list / open / claim 深度设备，`/dev/bus/usb` 权限也正常。
- 仓库自带的 OpenNI2 是 **2.2.0 (Build 33, 2021-02)**，它的 `PSLink`/`PS1080`
  驱动枚举时能拿到 8 个 USB 设备，但**一个都不打开**（LD_PRELOAD 拦截 `libusb_open`
  零调用；ARM64 二进制里也搜不到 VID/PID 立即数），于是对外报 0 个设备。

**修复**：换成 Orbbec 官方 ROS1 驱动包里自带的 OpenNI2 **2.3.0.88**
（关键差异：它带 `liborbbec.so` 驱动）。换上后立即枚举成功：

```
2bc5/060f@1/5 | Astra
```

落地方式（板上已做，源码已同步）：

1. `src/ros2_astra_camera/astra_camera/include/openni2` ← 2.3.0.88 头文件
2. `src/ros2_astra_camera/astra_camera/openni2_redist/arm64` ← 2.3.0.88 运行时
   （`libOpenNI2.so` + `OpenNI2/Drivers/liborbbec.so`、`libOniFile.so`）
3. **驱动目录里必须有 `liborbbec.so.0` / `libOniFile.so.0` 两个软链**，
   否则 `oniInitialize()` 直接返回失败（新库按 `.so.0` 找驱动）
4. 系统级 `/usr/lib/aarch64-linux-gnu/libOpenNI2.so.0` 同步替换（旧版备份在
   `/root/openni2_backup_*`）

**实测结果**：`/camera/color/image_raw` 与 `/camera/depth/image_raw` 均 30Hz
（640x480，`16UC1` 1mm），`depth_registration:=true` 深度内参与彩色完全一致
（fx=542.8），深度中位数 1.84m、最大 3.20m。

> 坑：`astra_camera` 必须用 2.3 的头文件重新编译。用 2.2 头文件配 2.3 库会在
> `Trying to open device` 处直接段错误（exit -11）。

### 1.3 源结构：官方 ROS 源 + d-robotics 源必须**同时**存在（不是冲突项）

X5 实机验证结论（2026-11）：

| 源 | 提供 | 说明 |
|---|---|---|
| `packages.ros.org` (`ros2.list`) | `ros-humble-*` 基础包（rclcpp 等 190 个） | 不能禁用 |
| `archive.d-robotics.cc/ubuntu-rdk-x5` (`sunrise.list`) | `tros-humble-*` 厂商包（58 个） | 依赖前者 |

TROS 的 `.deb` 是在官方 Humble 之上编译的，`tros-humble-*` 依赖 `ros-humble-*`，两个源同时启用才是正确配置。此前"同名包 ABI 不兼容"的判断不成立，按此禁用官方源会导致基础 ROS 全废。

---

## 2. 一次性执行顺序

### T-0：搬迁前（在 Orange Pi 上）

```bash
# 1. 导出两个第三方包的本地改动（都直接改在源码里，没有 patch 文件）
git -C src/ros2_astra_camera diff > ../vendor_astra_camera.patch
git -C src/ydlidar_ros2_driver diff > ../vendor_ydlidar.patch

# 2. 备份地图与位姿图（这是不可再生的资产）
tar czf ~/cerberus_maps_backup.tgz src/cerberus_mapping/maps/

# 3. 备份视觉基准数据：录一段 bag 用于 X5 上做精度对比
ros2 bag record -o ~/vision_baseline /cerberus/detections /cerberus/tracks \
    /camera/color/image_raw /camera/depth/image_raw

# 4. 记录基准帧率
ros2 topic hz /cerberus/detections > ~/baseline_hz.txt
```

### T-1：X5 上装环境

```bash
sudo bash TOOLS/migrate_x5/install_deps_x5.sh
```

### T-2：全量构建（先排除视觉，确认 10 个包全绿）

```bash
source /opt/tros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

此时应能启动：`cerberus_chassis` + `ydlidar` + `astra` + Nav2 + SLAM + 视觉。
（视觉重写已于 T-3 完成，不再需要 `--packages-skip cerberus_vision_cpp`。）

### T-3：视觉重写（已完成，2026-11-20）

`cerberus_vision_cpp` 已按 X5 BPU 重写并在板上编译、端到端跑通。实际落地：

| 保留（未改动） | 替换/新增 |
|---|---|
| `bounded_queue.hpp`、`v4l2_camera.*` | `nv12_preprocessor.*` 替代 `dvpp_preprocessor.*`（CPU letterbox + packed NV12，无 DVPP） |
| `semantic_projection_node.py`、`byte_tracker_node.py` | `bpu_inferencer.*`（hbDNN 加载/推理，ion 内存） |
| 话题/服务/参数接口全部不变 | `yolo_postprocessor.*` 替代 `yolov5_postprocessor.*`（anchor-free DFL，6 头） |
| — | `CMakeLists.txt` 删 CANN/ACLLite，改 find `dnn/hb_dnn.h` + `libdnn` |
| — | `models/yolov5s.om` → `models/yolo11n.bin`（官方制品，无需转换） |

关键实现事实（板上验证）：

- 模型输入：packed NV12 640×640，`HB_DNN_IMG_TYPE_NV12`；输出 6 个 F32 NHWC 头
  （每尺度 cls `[1,g,g,80]` + box `[1,g,g,64]`，stride 8/16/32）。
- **BPU DMA 只认 ion/hbmem 内存**：输入/输出张量必须 `hbSysAllocCachedMem` 分配，
  推理前 `hbSysFlushMem(CLEAN)`、读回后 `hbSysFlushMem(INVALIDATE)`。
  用普通 malloc 内存直接喂 `hbDNNInfer` 会触发 `Fatal BPU[0] error`。
- letterbox 填充色 127、坐标还原按官方 ultralytics_yolo C++ runtime 的几何，
  与模型校准约定（full-range NV12 / bt601_video）一致。
- 板上实测：单帧 BPU ≈ 87ms（yolo11n 单核），流水线约 11.5fps 提交上限。
  `infer_interval: 3` 下检测频率 ≈ 相机帧率/3。
- `infer_streams` 参数保留但忽略（X5 双核由 hbDNN 内部调度）。

构建：

```bash
source /opt/ros/humble/setup.bash && source /opt/tros/humble/setup.bash
colcon build --symlink-install --packages-select cerberus_vision_cpp
```

不再需要 `--packages-skip cerberus_vision_cpp`。模型转换脚本
`convert_yolov5_to_bin.sh` 仅在未来需要本地重训模型时才用。

### T-4：全量验收

见第 4 节。

---

## 3. 精确改动清单（4 个文件）

| 文件:行 | 现值 | 依据 |
|---|---|---|
| `src/cerberus_chassis/config/params.yaml:4` | ✅ 已改 `/dev/cerberus_chassis` | X5 40pin UART1（Pin 8 TX / Pin 10 RX），udev 软链 → `/dev/ttyS1` |
| `src/cerberus_chassis/cerberus_chassis/chassis_driver.py:37` | ✅ 已改同上 | 默认值 |
| `src/cerberus_chassis/launch/chassis_driver.launch.py:32` | ✅ 已改同上 | launch 默认值 |
| `src/ydlidar_ros2_driver/params/X4.yaml:9` | ✅ 已改 `/dev/cerberus_lidar` | udev 按 VID/PID 绑定 |
| `src/cerberus_monitor/config/monitor_params.yaml:11,50` | ✅ 已改 `127.0.0.1` | broker 就装在本机（`mosquitto.service`，监听 `0.0.0.0:1883`），远程访问改用那台机器的地址 |
| `src/cerberus_monitor/launch/monitor.launch.py` | ✅ 已修 | `overrides` 原来只传给 monitor_node，bridge 拿不到 `broker_host:=` 覆盖，导致遥测上行但指令无响应 |
| `src/cerberus_monitor/cerberus_monitor/remote_bridge.py` | ✅ 已修 | `_event(..., kind=kind)` 与形参 `kind` 冲突，下发导航目标时 TypeError 直接打挂 bridge（改为 `goal_kind`） |
| `src/cerberus_task/cerberus_task/mode_manager.py` | ✅ 已修 | `declare_parameter('classes_teleop', [])` 空列表在 rclpy 里落成 NOT_SET，切 teleop 抛 `ParameterUninitializedException` 打死仲裁器（改用哨兵值 + 视觉联动包 try） |

### 用 udev 把"平台差异"从代码里彻底剥离

`99-cerberus.rules` 把设备固定成 `/dev/cerberus_chassis` 和 `/dev/cerberus_lidar`，代码只认这两个名字，以后换板/换 USB 口都不用再改任何配置。

```bash
# 先确认 X5 上 40pin UART 的真实节点号（X5 不是 ttyAMA* 命名）
ls -l /dev/ttyS*
dmesg | grep -i "ttyS\|8250"
# X5 实测：只有 ttyS1(serial1@34070000) / ttyS5(serial5@341a0000) 能打开，
# 其余 ttySx 未使能。规则默认 ttyS1，打不开时脚本会提示改用 ttyS5。
sudo bash TOOLS/migrate_x5/install_udev.sh
```

> 接线：X5 40pin Pin 8（UART1_TXD）接 GD32 PA3（USART2_RX），X5 Pin 10（UART1_RXD）接 GD32 PA2（USART2_TX），GND 共地。接口为 3.3V TTL，必须 TX/RX 交叉。先用 `stty -F /dev/ttyS1 115200` 和环回测试确认端口可用；不要使用 `/dev/ttyS0` 系统调试口。

### 启动延迟已按 X5 实测重调（2026-11-21）

旧值 6/12/16/18/20/22/26/34/38/44s 是按"3 核、load 20+"定的。实测各阶段初始化
只有 1~2s，旧值下 Nav2 在 37.9s 就全部 active，44s 里有 6s 是空等。

现默认值：**5/10/14/15/18/20/20/28/26/32s**（chassis / lidar / camera / ekf /
vision / slam / navigation / rviz / set_pose / task），实测 Nav2 在
**31.9s** 完成 active，依赖顺序（相机早于视觉、定位早于导航）不变。

重测方法：跑一次 `bringup.launch.py`，按日志里各节点首条 `[ts] [node]` 的相对
时间排一遍，再留 3~4s 余量。

---

## 4. 全量验收清单

> **基线说明（2026-11-21）**：Orange Pi 已拆除（存储卡拔除），无法再导出对比基线。
> 第 2/5/7 项的“与 Orange Pi 一致”改为“X5 自测数据作为新基线”，不再做跨机对比；
> 第 8 项视觉精度按使用官方未微调模型决定跳过。

| # | 检查项 | 通过标准 | X5 实测（2026-11-21） |
|---|---|---|---|
| 1 | `colcon build` | 12 个包全部成功 | ✅ 11 个功能包 + `ros2_astra_camera` 全部编过 |
| 2 | `ros2 topic list` | 与 Orange Pi 上逐项一致 | ⚠️ 无基线；已记录 X5 当前清单作为新基线 |
| 3 | `ros2 topic hz` | `/odom` 50Hz、`/scan` ≥8Hz、彩色 ≥15Hz | ✅ 空载 odom 50.0 / imu 50.0 / scan 8.4 / 彩色 30 / 深度 30；满栈 odom 34~49（随负载） |
| 4 | 底盘 | 轮速限随、`state==RUN`、急停可锁存/解除 | ✅ 0.2m/s 目标实测峰值 0.198；ESTOP 可锁存与解除 |
| 5 | 雷达 | `/scan` 点数正常 | ✅ 8.4Hz，点数/量程正常 |
| 6 | 建图 | 与存档地图轮廓误差 < 5cm | ❌ 未复建 |
| 7 | Nav2 | 同目标点路径长度差 < 5% | ⚠️ 无基线；`compute_path_to_pose` 可正常出路径（10ms） |
| 8 | 视觉精度 | Ascend 与 X5 输出 diff < 1e-2 | ⏭ 跳过（官方模型，无基线） |
| 9 | 视觉帧率 | 记录实测值 | ✅ 检测 8~10Hz（BPU 88ms/帧），跟踪同步 |
| 10 | 跟随闭环 | 三指标对比 | ❌ 未做（需场地与人） |
| 11 | MQTT + 网页 | 面板遥控/状态/下发目标 | ✅ 面板 `http://100.103.205.8:8080`（Tailscale）：视频卡能出 640x480 MJPEG，状态卡有真实遥测（scan 8.4Hz、电池 11.17V/32%、网口、CPU），急停/解除/模式切换/导航目标下发均返回 ACCEPTED 并产生对应 event。面板人工控制实测：目标 250mm/s → 底盘轮速爬到 244mm/s，odom 前移 3.13m |
| 12 | 断电重启 | 连续 5 次自启成功 | ✅ 5/5 次通过（systemd 自启，0 崩溃、0 重启、全节点单实例；odom 31.7~49.8Hz、scan 8.4Hz、深度 17.9~24.8Hz、检测 8.4~9.7Hz） |
| 13 | 网页建图控制台 | 起停建图/互斥切换/保存地图 | ✅ 2026-11-22：`ros_probe` 服务上线；开始建图自动 stop cerberus-stack → mapping.launch.py 出图（/map 0.2s 新鲜、slam_toolbox/mode_manager 在节点表）→ 停止建图自动恢复整机栈；map.png 渲染 269x356 合法 PNG |

---

## 5. 迁移后必须同步更新的文档

- ✅ 已完成（2026-11-22）：`README.md` / `CONTROL_COMMANDS.md` 的
  "Orange AI Pro / Ascend / CANN / ACLLite / HwHiAiUser" 表述已改为
  RDK X5 / TROS / root；性能数据标注为 X5 实测
- `src/cerberus_vision_cpp/README.md`：依赖从 CANN 改为 TROS `dnn`
- 已删除过期的 `PROJECT_SUMMARY.md` / `PROJECT_REPORT.md` / `TROUBLESHOOTING.md`，
  实测数据统一记在本文件与各包 README
- 开机自启： `sudo bash TOOLS/migrate_x5/install_autostart.sh`，参数在
  `/etc/default/cerberus`，日志 `/var/log/cerberus/stack.log`。
  该脚本装三个单元：`cerberus-stack`（system.launch.py 整机栈）、
  `cerberus-panel`（网页 :8080）、`cerberus-probe`（建图探针 127.0.0.1:8095）。
  网页"开始建图"与整机栈互斥：探针先 `systemctl stop cerberus-stack` 释放
  雷达串口/odom TF，停止建图后自动恢复。手动命令行建图时同样要先停栈。
- 远程链路（2026-11-21 打通）：
  ```bash
  sudo apt-get install -y mosquitto mosquitto-clients ros-humble-web-video-server
  sudo tee /etc/mosquitto/conf.d/cerberus.conf <<'EOF'
  listener 1883 0.0.0.0
  allow_anonymous true
  persistence false
  EOF
  sudo systemctl restart mosquitto
  sudo bash TOOLS/migrate_x5/install_autostart.sh       # 同时装 cerberus-panel + cerberus-probe
  ```
  - `LAUNCH_ARGS` 必须带 `with_monitor:=true`，否则 `monitor_node` / `remote_bridge` 不启动
  - `cerberus-probe.service`（`ros2 run cerberus_probe_cpp ros_probe_cpp`，只监听 `127.0.0.1:8095`）给网页
    提供建图控制与系统总览；panel 经 `/probe/*` 反代。**建图与整机栈互斥**：网页点
    "开始建图"会先 `systemctl stop cerberus-stack`（释放雷达串口与 odom TF），
    "停止建图"后自动 `systemctl start cerberus-stack` 恢复定位导航。
  - broker / 面板 / 视频一律走**车的 Tailscale IP**（当前 `100.103.205.8`），
    远端手机/电脑与本地访问同一个地址，交换机/网段变了也不用改配置：
    - 面板 `http://100.103.205.8:8080`（`TOOLS/web/panel.py`）
    - 视频 `http://100.103.205.8:8090/stream?topic=/camera/color/image_raw&type=mjpeg&quality=60`
      （`web_video_server`，由 `system.launch.py` 的 `with_web_video`/`web_video_port` 控制）
  - broker 地址只维护一处：`src/cerberus_monitor_cpp/config/monitor_params.yaml`（原 `cerberus_monitor` 包的配置已迁入 C++ 包）。
    `system.launch.py` 读该文件作为 launch 默认值——**不要**把 launch 默认值改成空串，
    父 launch 的空串会覆盖子 launch 的默认值（`int('')` 直接把整机栈打挂）。
  - 视频不用 `ffmpeg -f v4l2 /dev/video0`：相机被 OpenNI2 独占，系统里没有
    `/dev/video*` 节点。
  - 链路：浏览器 → panel.py → MQTT `cerberus/cerberus_01/command` → remote_bridge
    → `/cerberus/mode/set_mode` + `/cmd_vel_teleop` → mode_manager 仲裁
    → `/cmd_vel_mux` → 底盘
  - broker 允许匿名且监听全部网卡，只应跑在 Tailscale 内，不要直接暴露公网

### 底盘“界面正常但轮子不转”：下行序号水位（2026-11-21 定位）

固件对下行帧做重放保护：只接受「比上次接受的水位靠前 32767 以内」的 `seq`，
否则**整帧静默丢弃**，但 `state/flags` 仍报 `RUN + LINK_OK + MOTION_EN`（记住
上一次的使能状态），所以从 ROS 侧看一切正常：`target_*_mmps=250`、状态 RUN，
只有 `speed_*_mmps=0`、odom 不动。

实测判定（停栈后手工发帧）：

| seq 起点 | 目标 250mm/s | 结果 |
|---|---|---|
| ~4100（低于水位） | 250 | 轮速 0，命令被丢 |
| ~45000（高于水位） | 250 | 轮速 223~239 |

水位被抬高到 30000+ 是因为调试脚本用过自己的 seq；正常单客户端不会出现。
修复：`seq_recovery.py` 增加「RUN 但轮速恒 0」判定（原来只判 DISABLED，
而固件在这种情况下报的是 RUN），并把前跳量从 0x8001 改成 0x4001 ——
0x8001 两次前跳只等于 +2，可能永远落在被拒的那半边；0x4001 四次覆盖整个
16 位空间。实测两次前跳后（4415 → 20900）轮速立即跟上。

另加两个护栏（否则会越跳越偏，已现场复现）：
- 本次指令期间**动过**就不再怀疑序号（`_seen_motion`）；
- 目标 < 250mm/s 时不算证据（那是轮速死区，本来就不转）。

### 轮速死区与补偿（2026-11-21 实测，车悬空）

| 指令 | 死区补偿后目标 | 底盘实测 L/R |
|---|---|---|
| 100 mm/s | 110/110 | 212/184（空载超调） |
| 110 mm/s | 110/110 | 43/43（峰值 152） |
| 120 mm/s | 120/120 | 114/114 |
| 150 mm/s | 150/150 | 146/141 |
| 250 mm/s | 250/250 | 239/233 |

- 底盘在 ~100mm/s 以下电机基本不转（固件 PWM 死区 + 履带静摩擦）。
- `chassis_driver` 的 `wheel_deadband_mmps: 110` / `wheel_deadband_floor_mmps: 20`：
  把 (20, 110) 之间的目标抬到 ±110，低于 20 视为噪声归零。
- 同时把 DWB 的 `min_vel_x` / `min_speed_xy` 从 0.0 提到 0.10，避免规划层给出
  走不动的速度；纯转向靠底盘死区补偿兜底。
- 悬空（空载）时固件速度环会在 1Hz 采样点上看来回振荡，落地带载后才平稳，
  上表只用于判断「能不能起转 / 左右是否对称」，不要当精度指标。
