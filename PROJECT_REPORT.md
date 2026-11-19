# Cerberus 移动平台：系统实现、问题排查与能力边界

> 单一入口文档。合并了原 `PROJECT_SUMMARY.md`（选题/答辩）与 `TROUBLESHOOTING.md`（排障记录）。
> 工程命令见 `CONTROL_COMMANDS.md`，包结构见 `README.md`。

---

## 0. 一页概览

- **平台**：Orange AI Pro 8 TOP（Ascend 310B），8 TOPS NPU，ROS 2 Humble
- **传感器**：2D LiDAR（YDLIDAR）+ Astra RGB-D + STM32 底盘（串口）
- **已闭环**：室内建图/定位/导航 + 视觉跟随 + 语义避障
- **未实现**：室外导航（无 GPS 融合）、仿真环境、相机标定流程
- **未证实**：时变椭圆避障占位的**通行效率收益**（原因见第 4 节）

---

## 1. 平台与运行基线

本节 CPU、load average 和话题频率数据均为 Orange AI Pro 8 TOP 上的现场测量记录。

| 项 | 值 |
|---|---|
| CPU | 4 核；厂商 cpuset `/CtrlCPU` 默认绑 0-2（`nproc`=3） |
| CPU3 | 实测 `busy=0%`，已放开：`echo 0-3 > /sys/fs/cgroup/cpuset/CtrlCPU/cpuset.cpus` |
| **load average** | **空载基线 ≈ 18**（厂商 NPU/媒体驱动 D 状态线程恒定计入） |
| 单套栈稳态 | `r=4`、`us 56%`、`sy 8%`、`id 36%` |

**判读负载不能看 load**，要看 `vmstat` 的 `r` / `us` / `sy` / `id`，
以及关键话题的频率抖动 std（正常 < 0.005）。

正常话题频率：`/scan` 8.2Hz、`/cmd_vel_mux` 20Hz、`/cerberus/detections` 5~7Hz、`/semantic_obstacles` 3.5Hz。

---

## 2. 系统组成与跟随链路

| 模块 | 职责 | 状态 |
|---|---|---|
| `cerberus_chassis` | STM32 串口驱动、安全管理、odom/IMU/GPS/超声/电池 | ✅ |
| `cerberus_vision` | YOLOv5(NPU) + ByteTrack + 深度反投影语义障碍 | ✅ 5~7Hz |
| `cerberus_mapping` | SLAM Toolbox / Cartographer，3 套实采地图 | ✅ |
| `cerberus_navigation` | AMCL/EKF + Nav2（DWB、NavFn）+ 双代价地图 | ✅ |
| `cerberus_task` | 跟随人节点、巡检航点调度、模式仲裁与速度安全转发 | ✅ 跟随与巡检已实现；waypoint 无调度器 |
| `cerberus_bringup` | 整机 launch，分阶段启动；system launch 可加任务层和远程桥 | ✅ |
| `cerberus_monitor` | ROS↔MQTT 遥测、可选 remote_bridge；网页控制台在 `TOOLS/web` | ✅ 命令代码已实现；需启用 bridge |
| 室外导航 | GPS 融合、经纬度航点 | ❌ |

### 跟随数据流

```
YOLOv5 → /cerberus/detections
      → ByteTrack → /cerberus/tracks（track_id + 像素速度）
      → semantic_projection（深度 ROI 反投影 + 时变椭圆占位）
        ├→ /semantic_obstacles        （局部代价地图）
        └→ /semantic_obstacles_static （全局代价地图）
      → follow_person（Nav2 目标 / 直连速度）
      → mode_manager（源仲裁，0.4s 心跳超时停车）
      → /cmd_vel_mux → chassis_driver → STM32
```

---

## 3. 能力边界（如实）

| 维度 | 状态 | 依据 |
|---|---|---|
| 室内建图/定位/导航 | ✅ 已验证 | 3 套实采地图，AMCL + Nav2 出速度 |
| 视觉跟随 | ✅ 已验证 | 60s 录制 `dist_total=4.0m`、`stuck_ratio=0.054` |
| 语义障碍入代价地图 | ✅ 链路通 | `/semantic_obstacles` 3.5Hz，Nav2 订阅有效 |
| 时变椭圆的**效益** | ❌ **未证实** | 见第 4 节 |
| 室外 | ❌ 零基础 | 无 `gps0` 融合、无 `navsat_transform`、`remote_bridge.py` 返回未实现 |
| 仿真 | ❌ 无 | 无 Gazebo/Isaac，换硬件需实机重调 |
| 相机标定 | ❌ 无流程 | 外参硬编码在 launch |

---

## 4. 实测数据（如实）

场景 `crossing_lane`：单人横穿，60 秒/次。
环境：4 核（CPU3 已放开）、AMCL 定位、`room_1029` 地图。

| 组 | `dist_total` | `stuck_ratio` | `min_clearance` | `brake` | `id_switch` | 备注 |
|---|---|---|---|---|---|---|
| Ours | 4.000 | 0.054 | 0.108 | 2 | **71** | 有效样本 1 个 |
| baseline | 5.370 | 0.035 | 0.141 | 3 | 26 | 有效样本 1 个 |
| baseline | 1.631 | 0.195 | 0.104 | 2 | 39 | 部分有效 |
| Ours | 0.035 | — | — | — | — | NO_MOTION，作废 |

### 结论

- **样本量不足**：Ours 仅 1 个有效样本，无法做统计比较
- **现有数据中 baseline 各项不劣于 Ours**
- **椭圆可能大范围退化**：`id_switch=71 次/60s`，速度估计频繁清零触发
  `ellipse_min_speed=0.15` 回退，椭圆多数时间与固定圆盘等价

### 技术解释

椭圆半长轴 = 包络 + `|v| × horizon/2`，依赖**同一 `track_id` 的帧间位移**。
`ByteTrack` 关联率良好（`1 检测 / 1 已关联`），但画面里同时存在 2~3 条轨迹
（人 + 误检的 tv monitor / chair / oven），`metrics.py` 取"方位最接近 0 的目标"
时在它们之间切换 → ID 频繁跳变 → 速度估计清零 → 椭圆退化。

**即：视觉误检污染跟踪 ID，进而破坏速度估计，最终让椭圆退化为圆盘。**

---

## 5. 关键技术问题与修复

### 5.1 Nav2 跟随「有目标但车完全不动」（最关键）

**现象**：`task/status` 持续 `following ... Nav2 规划跟随路径`，但 `/cmd_vel_mux` 恒 0，
底盘反复 `RUN ↔ DISABLED(CMD_EXPIRED)`。

**日志特征**：

```
[planner_server] Extrapolation Error: Requested time 1794486986.702794
                 but the earliest data is at time 1794487013...
                 when looking up transform from frame [odom] to frame [map]
[bt_navigator] Aborting handle. / Goal failed
```

关键：**`Requested time` 始终是同一个数字**，`earliest data` 却在增长。

**根因**：`follow_person._make_goal()` 给目标打 `now()` 时间戳，该 `PoseStamped`
被缓存进 `_desired_goal` 并重发；目标稳定时 `_request_navigation()` 因
`moved < goal_update_distance` 提前返回，goal 不再重建 → 时间戳定格。
Nav2 用 `goal.header.stamp` 查 `map→odom`，goal 存活几十秒后落在 tf buffer 之外，
planner 每个 BT tick 都 abort。

**修复**：stamp 显式置 0（tf2 对 0 表示"取最新可用变换"）。

```python
# 在 _send_desired_goal() 中
self._desired_goal.header.stamp.sec = 0
self._desired_goal.header.stamp.nanosec = 0
```

> 失败的尝试：①重发时刷新成 `now()`——goal 只发一次时照样腐烂；
> ②创建时不赋值——被原有显式赋值覆盖。必须显式归零。

**验证**：`grep -c Extrapolation` 从持续增长变为 0，随后 preflight 出现
`max|vx|=0.280`、位移 0.275m。

### 5.2 load 34→60、底盘数据全乱

**根因**：**三套栈叠加**。实例数：`astra_camera`×3、`bt_navigator`×3、`chassis_driver`×2、`ydlidar`×2。
两个 `chassis_driver` 同时读 `/dev/ttyAMA2` 撕碎串口帧——**与 CPU 无关，负载为 0 也会失败**。

**修复**：
- `TOOLS/start_stack.sh`：启动前检查已有 `ros2 launch` / 残留 `chassis_driver`，命中即拒绝（`FORCE_START=1` 可绕过）
- `TOOLS/stop_stack.sh`：先 TERM `ros2 launch` 主进程阻止 respawn，等 3s 再清子节点

**排查口诀**：

```bash
for n in chassis_driver astra_camera_no bt_navigator follow_person mode_manager; do
  printf "%-20s " "$n"; ps -eo comm --no-headers | grep -cx "$n"; done
```

必须全为 0 或 1。

### 5.3 `ros2` CLI 全部超时

**现象**：`ros2 param get` 挂 46s 后 `exit=124`，`--spin-time 30` 无效；
但节点间通信正常。`ros2 daemon start` 报 `Timed out waiting for daemon to become ready`。

**修复**：`TOOLS/sp_param.py`——rclpy 直连 `get_parameters`/`set_parameters`，
不经 daemon，输出格式与 `ros2 param get` 一致。`record_run.sh` 中 4 处调用已全部替换。

```bash
python3 TOOLS/sp_param.py get ellipse_enabled
python3 TOOLS/sp_param.py set ellipse_enabled false
```

**彻底修复（需停机）**：

```bash
bash TOOLS/stop_stack.sh
rm -f /dev/shm/fastrtps_*            # 曾有 145 个残留段
rm -f /run/user/1000/ros2-daemon*
ros2 daemon start
```

### 5.4 slam_toolbox 定位「活着但不更新」

**现象**：`map→odom` 的 TF 时间戳冻结在 26 分钟前，但进程 CPU 15%、`STAT=Sl`。

**根因**：`localization_slam_toolbox_node` 扫描匹配失败时不更新位姿、不报错。
诱导因素是车不在 posegraph 记录的位置附近（同房间但换了位置），
它不像 AMCL 能强制设定初始位姿。

**修复**：改 AMCL，支持强制 `initial_pose` 与全局重定位
（`/reinitialize_global_localization`，触发后**必须推车移动 1~2m** 才收敛）。

### 5.5 preflight 两类误判

| 误判 | 原因 | 修复 |
|---|---|---|
| `map->base` 偶发 FAIL | 单次 `lookup_transform(0.3s)` | 改 5 次重试 × 1s |
| 「原地转向」被判「底盘不动」 | 只查 `linear.x` 与位移 | 补 odom 的 `angular.z`，三者全 0 才失败 |

---

## 6. 毕设选题与贡献

推荐标题：

> **低成本移动平台的语义感知跟随系统实现与性能边界分析**

### 贡献点（不依赖"椭圆有效"这一未证结论）

1. 在 8 TOPS NPU + 2D LiDAR + RGB-D 约束下，实现「检测 → 跟踪 → 三维反投影 → 语义避障 → 速度控制」完整闭环
2. 设计时变各向异性椭圆占位，完成与 Nav2 代价地图、DWB 控制器的集成
3. **量化系统失效边界**：给出检测帧率、目标 ID 稳定性和预测式避障有效性的关系

### 必写的局限

- 检测帧率 5~7Hz，低于预测式避障所需的时间分辨率
- `id_switch` 频繁时椭圆退化为固定圆盘，是本方案的失效条件
- 室外未实现
- 无仿真，参数迁移依赖实机重调

---

## 7. 答辩 / 面试预案

**Q1：椭圆有没有提升效果？**

> 目前测不出差异。实机 `id_switch` 是 71 次/分钟，速度估计频繁清零，
> 椭圆大部分时间退化成圆盘，A/B 两组实际是同一个系统。
> 下一步是压低视觉误检和跟踪 ID 跳变，再做 5×2 组对照。

**不要编数字。** 这题追问率最高，编了必翻车。

**Q2：项目最难的地方？**

> 定位一个 Nav2 集成的隐蔽 bug：跟随节点给 `NavigateToPose` 的目标 `header.stamp`
> 填的是发送时刻且被缓存重发，目标存活几十秒后时间戳腐烂，planner 每个 BT tick
> 都用它查 `map→odom` TF，全部 `Extrapolation` abort，表现为「有目标、有感知、
> 但车完全不动」。修复是把 stamp 显式置 0。

可展开讲：现象 → 日志特征（`Requested time` 恒定）→ 排除 QoS/CPU/定位 →
根因 → 两次失败尝试 → 验证。

**Q3：怎么判断负载是否正常？**

> 不能看 load average。这台机器空载 load 就有 18，来自厂商 NPU/媒体驱动的
> D 状态线程；真实判据是 `vmstat` 的 runnable 队列与 `us/sy/id`，以及话题频率抖动 std。

**Q4：为什么用 AMCL 不用 SLAM Toolbox 定位？**

> slam_toolbox 的 localization 模式扫描匹配失败时静默冻结位姿，不报错、
> CPU 占用正常，但 `map→odom` 停止更新。AMCL 支持强制初始位姿和全局重定位，
> 行为更可预期，也更适合做可复现的 A/B 实验。

---

## 8. 后续路线

| 优先级 | 事项 | 目的 |
|---|---|---|
| 高 | 降低视觉误检（置信度阈值 / 类别白名单），压 `id_switch` | 让椭圆真正生效 |
| 高 | 固定起点（地贴）+ 每组 ≥5 次交替采集 | 得到统计结论 |
| 中 | 排查 `/scan` 偶发 `observation buffer not updated` | 局部代价地图稳定性 |
| 中 | ydlidar 串口偶发 `Checksum error` | 硬件层 |
| 低 | 相机标定流程、仿真环境 | 可迁移性 |
| 低 | GPS 融合 + 室外导航 | 论文中写作未来工作 |
