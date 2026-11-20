# 全量迁移到 RDK X5（一次性搬完）

目标：把当前 Orange Pi AI Pro 8T 上的整套软件栈**整体搬到 X5**，X5 成为唯一运行平台，不再保留双平台兼容。

---

## 0. 一句话说清工作量

| 类别 | 包数 | 处理 |
|---|---|---|
| 原样搬（不改一行代码） | 10 | `cerberus_msgs` `cerberus_description` `cerberus_chassis` `cerberus_mapping` `cerberus_navigation` `cerberus_task` `cerberus_monitor` `cerberus_bringup` `ros2_astra_camera` `ydlidar_ros2_driver` |
| 改配置值 | 4 个文件 | 串口名、雷达设备名、broker IP、启动延迟 |
| **重写** | 1 | `cerberus_vision`（Ascend ACL/DVPP → Horizon BPU） |

> 视觉之外没有任何"移植工作"，只有"装系统 + 装依赖 + 改 4 个值 + 重新编译"。

---

## 1. 三个必须先解决的阻塞项

### 1.1 【硬阻塞】没有源模型

`src/cerberus_vision/models/` **只有 `yolov5s.om`，没有 `.onnx` / `.pt`**。

`.om` 是 Ascend 的编译产物，**无法反编译成 onnx**，也无法转成 BPU 的 `.bin`。

必须做的准备（在搬迁开始前完成）：

- [ ] 找回原始 `yolov5s.pt` 训练权重，或导出好的 `yolov5s.onnx`（输入 1×3×640×640，输出 1×25200×85）
- [ ] 如果两者都已丢失 → 需要重新训练，这是数天级别的成本
- [ ] 准备 **200–300 张本场景实拍图**作量化校准集（直接用相机录一段再抽帧）

> 这一步没完成，视觉链路在 X5 上无法启动。其余 10 个包不受影响。

### 1.2 【硬阻塞】Astra 深度流可用性

`ros2_astra_camera` 依赖 `libuvc + OpenNI2`，aarch64 理论上可编译，但 X5 内核的 UVC 支持（等时传输、带宽）未经证实。

- [ ] 搬迁前先用一个最小 `libuvc` 例程在 X5 上抓 1 帧深度图
- [ ] 若失败 → 退路：`hobot_usb_cam` 只出彩色图，`follow_person` 走已有的"单目几何估距"分支

### 1.3 【软阻塞】TROS 与官方 ROS 源不可混装

X5 上用 **TROS Humble**，不要同时启用 `packages.ros.org` 的 jammy 源，同名包 ABI 不兼容。所有 `ros-humble-*` 从 TROS 源装。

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
colcon build --symlink-install --packages-skip cerberus_vision
source install/setup.bash
```

此时应能启动：`cerberus_chassis` + `ydlidar` + `astra` + Nav2 + SLAM，**除了视觉以外的全部功能**。

### T-3：视觉重写

按 `src/cerberus_vision/README.md` 里的 API 映射表重写 5 个 C++ 文件：

| 保留 | 重写 |
|---|---|
| `yolov5_postprocessor.cpp/.hpp`（纯 float 内存 + NMS，只需改 stride 解析） | `vision_node.cpp`（ACL → `hbDNN*`） |
| `bounded_queue.hpp` | `dvpp_preprocessor.cpp/.hpp`（DVPP → VPS / `hobot_codec`） |
| `semantic_projection_node.py`、`byte_tracker_node.py` | `CMakeLists.txt`（删 CANN/ACLLite，加 `dnn`） |
| — | `models/yolov5s.om` → `models/yolov5s.bin` |

模型转换：

```bash
bash TOOLS/migrate_x5/convert_yolov5_to_bin.sh /path/to/yolov5s.onnx /path/to/calib_images
```

### T-4：全量验收

见第 4 节。

---

## 3. 精确改动清单（4 个文件）

| 文件:行 | 现值 | 改为 | 依据 |
|---|---|---|---|
| `src/cerberus_chassis/config/params.yaml:4` | `/dev/ttyAMA2` | `/dev/cerberus_chassis` | 见下方 udev 说明 |
| `src/cerberus_chassis/cerberus_chassis/chassis_driver.py:40` | `/dev/ttyAMA2` | `/dev/cerberus_chassis` | 默认值，与 yaml 保持一致 |
| `src/cerberus_chassis/launch/chassis_driver.launch.py:32` | `/dev/ttyAMA2` | `/dev/cerberus_chassis` | launch 默认值 |
| `src/ydlidar_ros2_driver/params/X4.yaml:9` | CP2102 by-id 路径 | `/dev/cerberus_lidar` | 换板后 by-id 序列号可能变化 |
| `src/cerberus_monitor/config/monitor_params.yaml:11,50` | `10.50.240.172` | X5 实际网段的 broker IP | 两处都要改 |
| `src/cerberus_monitor/cerberus_monitor/monitor_node.py:38` | `10.50.240.172` | 同上 | 代码内硬编码，建议改为读参数 |
| `src/cerberus_monitor/cerberus_monitor/remote_bridge.py:226` | `10.50.240.172` | 同上 | 同上 |

### 用 udev 把"平台差异"从代码里彻底剥离

`99-cerberus.rules` 把设备固定成 `/dev/cerberus_chassis` 和 `/dev/cerberus_lidar`，代码只认这两个名字，以后换板/换 USB 口都不用再改任何配置。

```bash
# 先确认 X5 上 40pin UART 的真实节点号（X5 不是 ttyAMA* 命名）
ls -l /dev/ttyS*
dmesg | grep -i "ttyS\|8250"
# 把确认到的编号填进 99-cerberus.rules 的 KERNEL=="ttySx" 再安装
sudo bash TOOLS/migrate_x5/install_udev.sh
```

> 注意：Orange Pi 上的教训是 `/dev/ttyS0~ttyS3` 可能是 serial8250 占位节点、打不开。X5 上必须 `stty -F /dev/ttySx 115200` 实测能打开才算数。

### 启动延迟需要重调

`src/cerberus_bringup/launch/bringup.launch.py:971` 附近 `stagger` 的 6/12/16/18/20/22/26/34/38/44s 是按"3 核、load 20+"定的。X5 是 8 核 A55，启动更快，但 Nav2 单核性能更弱。第一轮保持原值跑通，再按实际启动耗时收紧，**不要一开始就改**。

---

## 4. 全量验收清单

| # | 检查项 | 通过标准 |
|---|---|---|
| 1 | `colcon build` | 11 个包全部成功，无警告级 ABI 问题 |
| 2 | `ros2 topic list` | 与 Orange Pi 上导出的结果**逐项一致** |
| 3 | `ros2 topic hz` | `/odom` 50Hz、`/scan` ≥8Hz、`/camera/color/image_raw` ≥15Hz |
| 4 | 底盘 | `/cmd_vel_mux` 下发后轮速跟上，`state==RUN`，急停可锁存/解除 |
| 5 | 雷达 | `/scan` 点数与 Orange Pi 一致，`fixed_resolution` 后端配对正确 |
| 6 | 建图 | 用 `room_1029` 复建一遍，与存档地图轮廓误差 < 5cm |
| 7 | Nav2 | 同一目标点规划路径长度差 < 5% |
| 8 | 视觉精度 | 同一张测试图，Ascend 与 X5 的 detection 输出数值 diff < 1e-2（坐标/置信度） |
| 9 | 视觉帧率 | 记录实测值，写回 `PROJECT_SUMMARY.md`（X5 单独一列，不与 Orange Pi 混用） |
| 10 | 跟随闭环 | 60s 场景复跑，`dist_total` / `stuck_ratio` / `id_switch` 三指标与基线对比 |
| 11 | MQTT + 网页 | 面板能遥控、能收状态、能下发导航目标 |
| 12 | 断电重启 | 连续 5 次上电，`stagger` 后全栈自启成功，底盘序号无盲区 |

---

## 5. 迁移后必须同步更新的文档

- `README.md` 与 `PROJECT_SUMMARY.md` 中所有 "Orange AI Pro / Ascend / CANN / ACLLite" 表述
- `PROJECT_SUMMARY.md` 第 3 节实测数据表：新增 X5 一列，**不得覆盖或混用**原数据
- `src/cerberus_vision/README.md`：依赖从 CANN 改为 TROS `dnn`
- `TROUBLESHOOTING.md`：新增 X5 专属条目（串口编号、TROS 源、模型对齐）
