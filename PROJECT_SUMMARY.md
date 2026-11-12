# 项目总结与对外表述

面向两种用途：
- **毕设**：选题口径、做了什么、局限在哪
- **求职**：技术亮点、可追问的细节、诚实的效果表述

排障细节见 `TROUBLESHOOTING.md`，工程命令见 `CONTROL_COMMANDS.md`。

---

## 1. 系统组成与状态

| 模块 | 职责 | 状态 |
|---|---|---|
| `cerberus_chassis` | STM32 串口驱动、安全管理、odom/IMU/GPS/超声/电池 | ✅ 可用 |
| `cerberus_vision` | YOLOv5（Ascend NPU）+ ByteTrack + 深度反投影语义障碍 | ✅ 可用（5~7Hz） |
| `cerberus_mapping` | SLAM Toolbox / Cartographer 建图，3 套实采地图 | ✅ 可用 |
| `cerberus_navigation` | AMCL/EKF + Nav2（DWB、NavFn）+ 双代价地图 | ✅ 可用 |
| `cerberus_task` | 模式仲裁、跟人（Nav2 模式 / 直连模式） | ✅ 可用 |
| `cerberus_bringup` | 整机 launch，分阶段启动 | ✅ 可用 |
| `cerberus_monitor` | ROS↔MQTT 桥、网页控制台 | ⚠️ 命令链路未接通 |
| 室外导航 | GPS 融合、navsat_transform、经纬度航点 | ❌ 未实现 |

### 跟随链路（已闭环）

```
YOLOv5 → /cerberus/detections
      → ByteTrack → /cerberus/tracks（track_id + 像素速度）
      → semantic_projection（深度 ROI 反投影 + 时变椭圆占位）
        ├→ /semantic_obstacles        （局部代价地图）
        └→ /semantic_obstacles_static （全局代价地图）
      → follow_person（Nav2 目标 / 直连速度）
      → mode_manager（源仲裁）
      → /cmd_vel_mux → chassis_driver → STM32
```

---

## 2. 能力边界（必须如实）

| 维度 | 状态 | 依据 |
|---|---|---|
| 室内建图/定位/导航 | ✅ 已验证 | 3 套实采地图，AMCL + Nav2 出速度 |
| 视觉跟随 | ✅ 已验证 | 60 秒录制，`dist_total=4.0m`，`stuck_ratio=0.054` |
| 语义障碍入代价地图 | ✅ 链路通 | `/semantic_obstacles` 3.5Hz，Nav2 订阅有效 |
| 时变椭圆的**效益** | ❌ **未证实** | 见第 3 节 |
| 室外 | ❌ 零基础 | 无 `gps0` 融合、无 `navsat_transform`、`remote_bridge.py` 直接返回未实现 |
| 仿真 | ❌ 无 | 无 Gazebo/Isaac，换硬件需实机重调 |
| 相机标定 | ❌ 无流程 | 外参硬编码在 launch，无标定脚本 |

---

## 3. 实测数据（如实）

场景：`crossing_lane`，单人横穿，60 秒/次。
采集环境：4 核（已放开 CPU3）、AMCL 定位、`room_1029` 地图。

| 组 | `dist_total` | `stuck_ratio` | `min_clearance` | `brake` | `id_switch` | 备注 |
|---|---|---|---|---|---|---|
| Ours | 4.000 | 0.054 | 0.108 | 2 | **71** | 有效样本 1 个 |
| baseline | 5.370 | 0.035 | 0.141 | 3 | 26 | 有效样本 1 个 |
| baseline | 1.631 | 0.195 | 0.104 | 2 | 39 | 部分有效 |
| Ours | 0.035 | — | — | — | — | NO_MOTION，作废 |

### 诚实的结论

- **样本量不足**：Ours 仅 1 个有效样本，无法做统计比较
- **现有数据中 baseline 各项不劣于 Ours**
- **椭圆机制可能大范围退化**：`id_switch=71 次/60s`，速度估计频繁清零触发
  `ellipse_min_speed=0.15` 回退，椭圆在多数时间里与固定圆盘等价

### 为什么会出现这种情况（技术解释）

椭圆半长轴 = 包络 + `|v| × horizon/2`，依赖**同一 `track_id` 的帧间位移**。
`ByteTrack` 自身关联率良好（`1 检测 / 1 已关联`），但画面内同时存在
2~3 条轨迹（人 + 误检的 tv monitor / chair / oven），`metrics.py` 取
"方位最接近 0 的目标"时会在它们之间切换，导致 ID 频繁跳变。

即：**视觉误检污染了跟踪 ID，进而破坏了速度估计，最终让椭圆退化为圆盘。**

---

## 4. 毕设选题表述

推荐标题：

> **低成本移动平台的语义感知跟随系统实现与性能边界分析**

### 贡献点（不依赖"椭圆有效"这个未证结论）

1. 在 ≤10 TOPS NPU + 2D LiDAR + RGB-D 的约束下，实现「检测 → 跟踪 → 三维反投影 → 语义避障 → 速度控制」完整闭环
2. 设计时变各向异性椭圆占位，并完成与 Nav2 代价地图、DWB 控制器的集成
3. **量化系统失效边界**：给出检测帧率、目标 ID 稳定性与预测式避障有效性的关系

### 必须写进"局限"的内容

- 检测帧率仅 5~7Hz，低于预测式避障所需的时间分辨率
- `id_switch` 频繁时椭圆退化为固定圆盘，是本方案的失效条件
- 室外场景未实现
- 无仿真环境，参数迁移依赖实机重调

---

## 5. 答辩 / 面试预案

### Q1：椭圆有没有提升效果？

> "目前测不出差异。实机数据里 `id_switch` 是 71 次/分钟，速度估计频繁清零，
> 椭圆大部分时间退化成圆盘，所以 A/B 两组实际是同一个系统。
> 下一步是压低视觉误检和跟踪 ID 跳变，再做 5×2 组对照。"

**不要编数字。** 这个问题追问率极高，编了必翻车。

### Q2：这个项目最难的地方在哪？

> 定位一个 Nav2 集成的隐蔽 bug：跟随节点给 `NavigateToPose` 的目标
> `header.stamp` 填的是发送时刻并被缓存重发，目标存活几十秒后时间戳腐烂，
> planner 每个 BT tick 都用它查 `map→odom` TF，全部 `Extrapolation` abort，
> 表现为「有目标、有感知、但车完全不动」。修复是把 stamp 显式置 0。

这个话题可以展开 10 分钟：现象 → 日志特征（`Requested time` 恒定）
→ 排除 QoS/CPU/定位 → 根因 → 两次失败尝试 → 验证。

### Q3：怎么判断系统负载是否正常？

> "不能看 load average。这台机器空载时 load 就有 18，来自厂商 NPU/媒体驱动的
> D 状态线程；真实判据是 `vmstat` 的 runnable 队列和 `us/sy/id`，
> 以及关键话题的频率抖动 std（正常 <0.005）。"

### Q4：为什么用 AMCL 不用 SLAM Toolbox 定位？

> "slam_toolbox 的 localization 模式在扫描匹配失败时会静默冻结位姿——
> 不报错、CPU 占用正常，但 `map→odom` 时间戳停止更新。车换位置后
> 复现率很高。AMCL 支持强制初始位姿和全局重定位，行为更可预期，
> 也更适合做可复现的 A/B 实验。"

---

## 6. 后续路线（按优先级）

| 优先级 | 事项 | 目的 |
|---|---|---|
| 高 | 降低视觉误检（置信度阈值 / 类别白名单），压 `id_switch` | 让椭圆真正生效，A/B 才有意义 |
| 高 | 固定起点（地贴）+ 每组 ≥5 次交替采集 | 消除场景噪声，得到统计结论 |
| 中 | 排查 `/scan` 偶发 `observation buffer not updated` | 局部代价地图稳定性 |
| 中 | ydlidar 串口偶发 `Checksum error` | 硬件层，影响 `/scan` 抖动 |
| 低 | 补相机标定流程、仿真环境 | 提升可迁移性 |
| 低 | GPS 融合 + 室外导航 | 扩展开场景（论文中写为未来工作） |
