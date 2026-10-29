# cerberus_task — 多功能任务层

把车做成**可扩展的多功能移动平台**：同一套速度链路和同一套模式接口，
挂不同的"模式节点"就是不同的产品。

```
                    ┌──────────────────────────────┐
  /cerberus/mode    │        mode_manager          │   cmd_vel_mux
  ──── set_mode ───▶│  （速度仲裁 + 模式状态机）    │──────────────▶ chassis_driver
                    └──────────────────────────────┘        （底盘唯一入口）
                        ▲            ▲            ▲
              cmd_vel_follow   cmd_vel      （预留）
                        │            │
               follow_person       Nav2 (controller→velocity_smoother)
              （模式 1，已实现）    （模式 2/3 复用）
```

## 为什么要有仲裁器

各模式自己驱动小车，但**底盘只能有一个速度来源**。Nav2 往 `cmd_vel` 发速度，
跟随节点也要发速度，两个发布者挂在同一话题上，谁后发谁生效 —— 车会抽搐。

所以：**任何模式都不许直接写 `cmd_vel`**，各自发到 `cmd_vel_<模式>`，
由 `mode_manager` 按当前模式选一路转发到 `cmd_vel_mux`，底盘只订 `cmd_vel_mux`。

## 三个模式

| 模式 | 干什么 | 速度来源 | 状态 |
|---|---|---|---|
| `follow` | 跟随人搬货小车 | `follow_person` → `cmd_vel_follow` | ✅ 已实现 |
| `patrol` | 室内巡检避障 | Nav2 → `cmd_vel` | 速度链路已通，缺航点任务节点 |
| `waypoint` | 室外点到点 | Nav2 → `cmd_vel` | 速度链路已通，缺航点任务节点 |
| `idle` | 不动，等指令 | — | ✅ |
| `estop` | 软急停 | — | ✅ |

patrol 和 waypoint 共用 Nav2 的速度输出，因为它们需要的都是"代价地图 + DWB 避障"，
差别只在于**谁来决定目标点**。以后写 `patrol_node` / `waypoint_node` 时，
它们只管发 `navigate_to_pose` 或 `follow_waypoints`，速度链路一行都不用改。

## 对外接口

| 类型 | 名字 | 消息 | 用途 |
|---|---|---|---|
| 服务 | `/cerberus/mode/set_mode` | `cerberus_msgs/srv/SetMode` | 切模式（顺带切视觉白名单） |
| 服务 | `/cerberus/mode/get_mode` | `std_srvs/srv/Trigger` | 查当前模式 |
| 话题 | `/cerberus/mode/state` | `std_msgs/String` | 当前模式，1Hz 心跳 + 切换时立即发 |
| 话题 | `/cerberus/task/command` | `cerberus_msgs/msg/TaskCommand` | 外部下发任务指令 |
| 话题 | `/cerberus/task/status` | `cerberus_msgs/msg/TaskStatus` | 各模式回报状态 |

这三个话题/服务就是"插座"。加新模式只换插头，不用改插座。

## 跑起来

```bash
# 整机（不带任务层，行为与以前完全一致）
ros2 launch cerberus_bringup bringup.launch.py slam_map:=.../room_1029

# 整机 + 任务层，上电就跟着人走
ros2 launch cerberus_bringup bringup.launch.py slam_map:=.../room_1029 \
  use_task:=true task_mode:=follow

# 只有任务层（底盘等已在别的终端起着，注意底盘的 cmd_vel 要 remap）
ros2 launch cerberus_task task.launch.py mode:=follow
```

`use_task` 默认 **false**：不打开时底盘依旧直接订 `cmd_vel`，现有链路零变化。

## 运行中切换

```bash
# 开始跟人
ros2 service call /cerberus/mode/set_mode cerberus_msgs/srv/SetMode "{mode: follow}"

# 换成巡检（速度来源切换为 Nav2）
ros2 service call /cerberus/mode/set_mode cerberus_msgs/srv/SetMode "{mode: patrol}"

# 停下
ros2 service call /cerberus/mode/set_mode cerberus_msgs/srv/SetMode "{mode: idle}"

# 查状态
ros2 service call /cerberus/mode/get_mode std_srvs/srv/Trigger "{}"
ros2 topic echo /cerberus/task/status
```

切模式时视觉白名单会自动跟着换（跟随只要 `person`，巡检要 `person/chair/...`），
省 NPU。不想要这个副作用：

```bash
ros2 param set /mode_manager auto_vision false
```

## 模式 1：跟随人

### 它怎么测距

YOLO 只给 2D 框。要把人变成"前方 1.0m、偏左 8°"，用**两条路，深度优先、单目兜底**。

#### 主路：深度图

在检测框的下半部（腿/躯干，避开头部后面的背景）取有效深度，取近端 15% 分位数
当目标表面距离。真三维信息，不受人站姿、个子高矮影响。

**用深度图，不用点云**：

| 形式 | 每帧 | @10Hz |
|---|---|---|
| `/camera/depth/image_raw`（`16UC1` 640×480） | 614 KB | 6 MB/s |
| `/camera/depth/points`（PointCloud2 307200 点） | 5~10 MB | 50~100 MB/s |

跟随只需要框里那几十个像素，没理由搬 30 万个点。而且点云本来就是驱动从深度图
逐点转换出来的，直接用上游数据既省带宽又少一道 CPU。

前置条件：bringup 里已开 `depth_registration:=true`，深度图配准到彩色光学系，
所以检测框的像素坐标可以直接拿来裁 ROI。

#### 备路：单目 + 地面约束

Astra Pro Plus 有效深度 **0.6~8m**，人走紧跟到半米时深度直接丢点 —— 而跟随场景
里这太常见。所以留一手：人站在地上，检测框**底边就是脚踩地面的位置**。

```
v_n     = (y_bottom - cy) / fy        # 脚在光轴下方多少个焦距
depth   = camera_height / v_n         # 沿光轴距离
dist    = depth * hypot(x_n, 1)       # 斜距
bearing = atan(x_n)                   # 相对车头方位，左正右负
```

成立前提：相机光轴基本水平（URDF 里 `camera_pitch: 0`）、离地高度已知
（`camera_height: 0.150`，与 URDF `camera_z` 一致）。

#### 为什么两条都要

| | 0.35m | 0.6m | 1.5m | 2.5m | 4m |
|---|---|---|---|---|---|
| 深度 | 失效 | 可用 | 准 | 准 | 勉强 |
| 单目 | 准 | 准 | 准 | 可用 | 误差爆炸 |

覆盖区间正好互补。当前用的是哪条，状态里直接写着：`d=1.02m(depth)` /
`d=0.48m(ground)`。每 30s 还会打一条来源统计：

```
测距来源统计（近 30s）：深度 287 帧 / 单目 13 帧（共 300 帧，深度占比 96%）
```

深度占比长期偏低 = 深度流有问题（黑色衣物、逆光、超量程），该查相机了。

#### 单目分支的现场标定

深度正常时基本用不到。若确实大面积回退到单目，人站 1m 读一次 `d=`、站 2m 读一次，
把 `distance_scale` 设成 `真值/读数` 的平均：

```bash
ros2 param set /follow_person distance_scale 1.15
```

完全不需要深度时可以用 `use_depth: false` 关掉。

### 控制律

```
err_d = dist - follow_distance        # >0 太远，要前进
err_a = bearing                       # >0 人在左边

|err_a| > turn_first_angle  → 原地转（v=0），别斜着冲
否则  v = k_linear * err_d，乘 (1 - |err_a|/angle_slow) 转弯降速
      w = k_angular * err_a
两个误差都进死区  →  完全停（人站着不动，车也不该抖）
```

**只前进不后退**：车尾没有传感器，人贴太近时停车等人自己走开。

### 安全

| 情况 | 行为 |
|---|---|
| 前向 ±25° 内激光 < 0.35m | 立刻停（人贴着车头时 PID 想往前，但它其实挡路） |
| 目标丢失 > 2s | 停车 |
| 目标丢失 > 8s | 原地慢转找人（`search_rotate: true`） |
| 雷达超时 > 1s | 限速到 50%（不是完全停：教学演示时雷达线松了也能跑） |
| 模式不是 follow | 一帧 0 速度后彻底闭嘴 |

### 状态机

`idle` → `searching` → `following` / `turning` / `blocked` / `target_lost`

用 `ros2 topic echo /cerberus/task/status` 能看到 `state` 和 `message`
（`message` 里是 `d=1.02m(depth) b=+0.11rad v=0.12 w=+0.05`，调参时很好用）。

## 加第四个模式要改哪里

1. 写 `cerberus_task/<新模式>.py`，实现三件事：
   - 订阅 `/cerberus/mode/state`，模式不是自己就闭嘴
   - 发速度到 `cmd_vel_<新模式>`
   - 发状态到 `/cerberus/task/status`
2. `setup.py` 的 `entry_points` 加一行
3. `mode_manager.py` 的 `MODES` 加名字、`declare_parameter('source_<新模式>')` 加话题
4. `task.launch.py` 的 `MODE_NODES` 加一行

底盘、Nav2、视觉、bringup 全都不用动。
