# cerberus_explore_cpp —— 自主建图（frontier 探索）

在 slam_toolbox 的 `/map` 上找"已探索与未探索的交界"（frontier），用 Nav2 的
`NavigateToPose` 一个个去，直到没有可用边界为止。**只发导航目标，绝不发
`cmd_vel`**——速度出口仍然只有 `mode_manager`，它那边的 `source_timeout`
是最后一道停车保险。

## 它在整条链路里的位置

```
mapping.launch.py explore:=true
  └─ 底盘 / 雷达 / EKF / slam_toolbox(mapping) / Nav2(online, map:='')
       └─ explore_node   /map + TF + /cerberus/mode/state
             └─ NavigateToPose -> Nav2 -> cmd_vel
                                -> mode_manager(waypoint) -> cmd_vel_mux -> 底盘
```

不进入 `bringup.launch.py`：自主建图属于"建图态"，和整机栈互斥（共用雷达
串口和 odom TF）。

## 算法（一个周期，1 Hz）

1. **边界掩膜**：自由格且 8 邻域含未知格。
2. **聚类**：4 邻域 BFS，丢掉小于 `min_frontier_cells` 的碎簇。
3. **测地距离**：从机器人所在自由格做一次 4 邻域 BFS。
   **这是正确性核心**——用欧氏距离会选到"隔墙 0.5 m"的边界，规划必定失败，
   然后一路拉黑把整张图废掉。
4. **选点**：簇内测地最近的格 → 周围 3 格内挑离障碍最远的自由格（避免终点
   落进 costmap 的 inflation，那会让 planner 直接 ABORT）→ 过滤黑名单 →
   取测地距离最小者。切换带 20% 滞后，防两个等距边界来回摆头。
5. **发目标**：`NavigateToPose`（map 系），yaw 朝簇质心，也就是朝未探索一侧。
6. **失败处理**：Nav2 返回失败 / 目标超时 / 长时间无进展 → 该点周围
   `blacklist_radius` 内 `blacklist_ttl` 秒不再尝试；目标处的边界已被探掉 →
   撤销换下一个。
7. **结束**：连续 `finish_confirm_cycles` 轮没有可用边界 → 发
   `/cerberus/explore/state` 的 `state=finished`，**不自动保存地图**。

`/cerberus/mode/state` 不是 `waypoint` 时**不发目标**并撤销在途目标：别的模式下
Nav2 出的速度会被 `mode_manager` 当"非激活源"丢掉，车不动却会触发"无进展"，
把整次探索的边界全拉黑。

## 参数

见 [config/explore_params.yaml](config/explore_params.yaml)。距离类参数都是米，
格数在选点时按当前地图分辨率换算。常用几个：

| 参数 | 默认 | 说明 |
|---|---|---|
| `min_frontier_cells` | 10 | 0.05 m 下约 0.5 m 长，滤噪声尖角 |
| `min_goal_distance` / `max_goal_distance` | 0.5 / 8.0 | 目标范围（m） |
| `goal_clearance` | 0.28 | 终点离障碍最小距离，比 car_v3 内切半径 0.202 留余量 |
| `blacklist_radius` / `blacklist_ttl` | 0.8 / 180 | 失败点冷却 |
| `goal_timeout` / `no_progress_timeout` | 120 / 30 | 超时判失败（s） |
| `finish_confirm_cycles` | 5 | 防地图刷新抖动误判结束 |

## 自检

```bash
ros2 run cerberus_explore_cpp explore_node --selftest
```

9 组合成地图用例：单房间、被墙围住的不可达边界、测地 vs 欧氏、全封闭、
碎边界、黑名单 TTL、0.15 m 窄缝、地图 origin 平移、机器人压在障碍上，
外加"已建区域只有几十厘米"的起步兜底。
不依赖 ROS、不依赖机器人，车下随时可跑。

## 状态话题

`/cerberus/explore/state`（`std_msgs/String`，JSON）：

```json
{"state":"exploring","clusters":3,"goal":true,"goal_x":4.10,"goal_y":-1.25,
 "dist":3.42,"blacklist":0,"elapsed":37.5}
```

`state` 取值：`wait_map` / `stale_map` / `no_tf` / `wait_nav` / `robot_off_map` /
`paused_mode` / `exploring` / `goal_sent` / `no_frontier` / `finished`。
探针 `/status` 的 `explore` 字段就是它，网页建图卡片直接显示。

## 已知限制

- 只做 2D 单层探索，门坎、玻璃、家具底下这类"到了也探不出来"的地方靠黑名单
  跳过，不会想办法克服。
- 位姿漂移会在长距离探索时累积，建议单次限定单房间/单层尺度。
- `global_costmap` 的 StaticLayer 跟随 slam 长图的行为需要在实车上确认
  （Humble 里新图变大会 `resizeMap`，但这条链路没在 X5 上验证过）；若不涨，
  退到 `nav2_params_rolling.yaml` 或把 `/scan` 也作为全局障碍源。
- 无 Gazebo/Isaac 仿真，算法之外的验证只能用合成地图 + 实车。
