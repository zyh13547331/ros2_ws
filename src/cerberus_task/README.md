# cerberus_task — 多功能任务层

把车做成**可扩展的多功能移动平台**：同一套速度链路和同一套模式接口，
挂不同的"模式节点"就是不同的产品。

```
                    ┌──────────────────────────────┐
  /cerberus/mode    │        mode_manager          │   cmd_vel_mux
  ──── set_mode ───▶│  （速度仲裁 + 模式状态机）    │──────────────▶ chassis_driver
                    └──────────────────────────────┘        （底盘唯一入口）
                        ▲
                    cmd_vel
                        │
        follow_person ──┴── Nav2 (controller→velocity_smoother)
        (person target)     (costmaps + obstacle avoidance)
```

## 为什么要有仲裁器

所有移动模式都通过 Nav2 规划路径和生成速度；`mode_manager` 仅在当前移动模式
转发 Nav2 平滑速度 `/cmd_vel` 到 `/cmd_vel_mux`，底盘只订 `/cmd_vel_mux`。

## 三个模式

| 模式 | 干什么 | 速度来源 | 状态 |
|---|---|---|---|
| `follow` | 跟随人搬货小车 | `follow_person` → `/navigate_to_pose` → Nav2 → `cmd_vel` | ✅ 已实现 |
| `patrol` | 室内巡检避障 | `patrol_executor` → `/navigate_to_pose` → Nav2 → `cmd_vel` | ✅ 已实现（需路线文件） |
| `waypoint` | 室外点到点 | Nav2 → `cmd_vel` | 速度链路已通，缺航点任务节点 |
| `idle` | 不动，等指令 | — | ✅ |
| `estop` | 软急停 | — | ✅ |

跟随、patrol 和 waypoint 共用 Nav2 的速度输出和避障代价地图，差别只在于谁决定
目标点。跟随节点基于相机检测生成 map 系人后方目标；Nav2 结合激光和视觉语义
障碍规划路径。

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
ros2 launch cerberus_bringup bringup.launch.py

# 整机 + 任务层，上电就启用 Nav2 避障跟随（依赖可用地图/定位）
ros2 launch cerberus_bringup bringup.launch.py \
  use_task:=true task_mode:=follow

# 仅启动任务层时，底盘、相机、视觉、雷达、定位和 Nav2 必须已运行
ros2 launch cerberus_task task.launch.py mode:=follow
```

`use_task` 默认 **false**：不打开时底盘依旧直接订 `cmd_vel`，现有链路零变化。

## 运行中切换

`task.launch.py` 只会启动**初始模式**对应的模式节点。要使用跟随，启动时必须
指定 `mode:=follow`（或整机启动时指定 `task_mode:=follow`）。如果以默认
`idle` 启动，之后调用服务切到 `follow` 不会动态创建 `follow_person` 节点，
车辆会保持停止。若最初以 `follow` 启动，运行时切到 `idle` 再切回 `follow`
则可复用仍在运行的跟随节点。

```bash
# 开始跟人
ros2 service call /cerberus/mode/set_mode cerberus_msgs/srv/SetMode \
  "{mode: follow, vision_enabled: true, enable_classes: []}"

# 换成巡检（速度来源切换为 Nav2）
ros2 service call /cerberus/mode/set_mode cerberus_msgs/srv/SetMode \
  "{mode: patrol, vision_enabled: true, enable_classes: []}"

# 停下
ros2 service call /cerberus/mode/set_mode cerberus_msgs/srv/SetMode \
  "{mode: idle, vision_enabled: false, enable_classes: []}"

# 查状态
ros2 service call /cerberus/mode/get_mode std_srvs/srv/Trigger "{}"
ros2 topic echo /cerberus/task/status
```

`SetMode` 的 `vision_enabled` 请求字段当前不由 `mode_manager` 使用；视觉是否开关
由当前模式及 `auto_vision`、`vision_off_when_idle` 参数决定。非空
`enable_classes` 可覆盖模式默认白名单，空数组则使用模式默认值。

切模式时视觉白名单会自动跟着换（跟随检测 `person` 作为目标，同时检测
`chair/bicycle/car` 供语义避障；巡检使用自己的类别白名单），
省 NPU。`mode_manager` 的这些配置在启动时读取；本节点没有动态参数回调。
不要用 `ros2 param set` 期望运行中改变它们。若要关闭自动视觉联动，在
`config/task_params.yaml` 的 `mode_manager.ros__parameters` 下设置
`auto_vision: false`，然后重启任务层。不想 idle/estop 时关闭视觉，则设置
`vision_off_when_idle: false`。

```bash
# 查看当前配置（不修改）
ros2 param get /mode_manager auto_vision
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
（`camera_height: 0.135`，与 URDF `camera_z` 一致）。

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

相机现已装在左右中线（`y=0`）、离地 135mm，`bearing_offset` 应为 **0**、
`distance_scale` 应为 **1.0**。深度正常时不需要动这两个值。

只有确实存在装配/镜头系统误差时才标定：人站 1m 读一次 `d=`、站 2m 读一次，
把 `distance_scale` 设成 `真值/读数` 的平均；若稳态方位角恒有偏，再用
`bearing_offset = -b` 校正。旧偏置相机留下的非 0 值会引入系统性偏差，
节点启动时会打一条告警。

在 `config/task_params.yaml` 的 `follow_person.ros__parameters` 下修改
`distance_scale`，然后重启任务节点使其重新加载参数。`follow_person` 会在启动时
把参数读入内部控制变量，运行中的 `ros2 param set` 不会改变实际测距。

完全不需要深度时可以用 `use_depth: false` 关掉。

### 路径规划

跟随节点将目标人的相机测距结果通过 TF 转换到 `map`，在人后方
`follow_distance` 生成一个 `NavigateToPose` 目标。目标变化超过
`goal_update_distance` 且满足更新间隔后，旧目标会取消并提交新目标。
Nav2 全局/局部代价地图和 DWB 负责路径规划与障碍绕行，经过
`velocity_smoother` 的 `/cmd_vel` 再由仲裁器转发给底盘。

### 安全

Nav2 局部代价地图使用 `/scan` 和 `/semantic_obstacles`；视觉投影把白名单内的
人员、椅子、自行车和汽车合成为障碍点。跟随节点只把 `person` 当跟随目标，
并在前向雷达数据超时或近障时撤销导航目标。
这不是安全认证的防撞系统：实车仍须保留实体急停并有人看护。目标检测、TF、
定位或代价地图异常时不要继续自主运行。

| 情况 | 行为 |
|---|---|
| Nav2 局部代价地图中的激光/语义障碍 | DWB 规划可行的避障路径；无可行轨迹时 Nav2 停止/报错 |
| 前向 ±25° 内激光 < 0.35m | 跟随节点取消当前导航目标 |
| 近障持续超过 `safe_stop_hold`（默认 2s） | 进入 `safe_stop`，停车持续监测；障碍解除后自动恢复，无需人工介入 |
| 雷达超过 1s 未更新 | 跟随节点取消目标，雷达恢复后再继续 |
| 目标丢失超过 2s | 取消目标并停车，不盲目搜索旋转 |
| 检测年龄超过 `uncertain_timeout`（默认 0.25s） | 进入 `uncertain`，降速到 `uncertain_speed_scale` 并保持朝向 |
| 跟随距离达到目标 | 不再下发导航目标，保持距离 |
| 模式不是 follow | 取消跟随导航目标；仲裁器不转发 Nav2 速度 |
| 收到 `/cerberus/nav/cancel` | 立即取消本节点持有的 Nav2 目标 |

### 导航撤销（模式切换时不留旧目标）

`mode_manager` 只转发速度、不持有 Nav2 goal handle，无法自己 cancel。它离开
`follow`/`patrol`/`waypoint` 时会在 `/cerberus/nav/cancel`
（`std_msgs/msg/String`，内容为切换原因）广播一条通知；`follow_person`、
`remote_bridge` 等目标持有者订阅后各自 `cancel_goal_async()`。切模式后
`switch_blank` 默认静默 0.5s，用于排空 Nav2 收尾阶段的尾速。

### 状态机

`idle` / `no_camera` / `searching` / `no_tf` / `rejected` / `target_lost` /
`no_scan` / `blocked` / `safe_stop` / `waiting_nav2` / `no_localization` /
`uncertain` / `following`

用 `ros2 topic echo /cerberus/task/status` 能看到 `state` 和 `message`
（会显示测距来源、相对方位和人与机器人的距离）。

## 模式 2：巡检航点

`patrol_executor` 按路线文件依次下发 `NavigateToPose`，本节点只决定“下一个去哪”，
路径与避障仍由 Nav2 负责：

- 路线文件：`config/patrol_route.yaml`（`waypoints: [{x, y, yaw|yaw_deg, label, pause}]`），
  安装后位于包的 share 目录；也可用参数 `route_file` 指向别处。
- 失败重试 `max_retries` 次，仍失败按 `skip_on_failure` 跳过或停止。
- `/cerberus/task/skip`（`std_srvs/srv/Trigger`）人工跳过当前点。
- 离开 `patrol` 模式会取消当前目标并保留进度，切回来从当前点继续。
- 目标 `header.stamp` 置 0，避免长时间存活后 TF 外插导致 planner abort。

```bash
ros2 launch cerberus_bringup bringup.launch.py use_task:=true task_mode:=patrol
ros2 service call /cerberus/task/skip std_srvs/srv/Trigger "{}"
ros2 topic echo /cerberus/task/status
```

## 加第四个模式要改哪里

1. 写 `cerberus_task/<新模式>.py`，实现三件事：
   - 订阅 `/cerberus/mode/state`，模式不是自己就闭嘴
   - 向 Nav2 提交导航目标，不直接发布底盘速度
   - 发状态到 `/cerberus/task/status`
2. `setup.py` 的 `entry_points` 加一行
3. `mode_manager.py` 的 `MODES` 加名字、`declare_parameter('source_<新模式>')` 加话题
4. `task.launch.py` 的 `MODE_NODES` 加一行

底盘、Nav2、视觉、bringup 全都不用动。
