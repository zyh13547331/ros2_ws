# cerberus_explore_cpp —— 自主建图集成层

探索算法使用成熟开源实现
[`frontier_exploration_ros2`](https://github.com/mertgulerx/frontier_exploration_ros2)
（v1.6.1，commit `b8999d7`，源码在 `src/frontier_exploration_ros2/`）：
WFD frontier 检测 + 决策图优化 + MRTSP 边界排序，通过 Nav2 `NavigateToPose`
逐个目标探索。

本包只保留 Cerberus 集成部分：

- `explore_bridge`：把上游的 `/explore/frontiers`、`/exploration_complete`、
  Nav2 动作状态汇总成原来的 `/cerberus/explore/state` JSON，供探针 `/status`
  和网页建图卡片显示。
- `launch/explore.launch.py`：同时拉起 `frontier_explorer` 与 `explore_bridge`。
- `config/explore_params.yaml`：上游参数 + Cerberus 实测必改项。

## 链路

```
mapping.launch.py explore:=true（实车）
  └─ 底盘 / 雷达 / EKF / slam_toolbox / Nav2
       └─ frontier_explorer  /map + global/local costmap + TF
             └─ NavigateToPose -> Nav2 -> cmd_vel
                                -> mode_manager(waypoint) -> cmd_vel_mux -> 底盘
       └─ explore_bridge     -> /cerberus/explore/state

full.launch.py use_explore:=true / 探针 /mapping/start {explore:true}（仿真）
  └─ ros2 launch cerberus_explore_cpp explore.launch.py use_sim_time:=true
```

探索只发导航目标，绝不直接发 `cmd_vel`。Nav2 速度仍必须经 `mode_manager`
的 `waypoint` 模式放行；`mapping.launch.py explore:=true` 和探针仿真启动路径
都会自动切到 waypoint。

## 相对上游默认值的必改项（仿真实测原因）

| 参数 | 值 | 原因 |
|---|---|---|
| `frontier_map_optimization_enabled` | `false` | 决策图优化会把 free 膨胀进 unknown，目标点落进 `/map` 的 unknown 格；本项目 Nav2 planner 都是 `allow_unknown: false`，会一直 `no valid path found` 卡死 |
| `goal_preemption_enabled` | `false` | 开启时约每 2s 抢占重发目标，机器人贴家具/墙边时 Nav2 的恢复行为跑不完，原地卡死 |
| `frontier_suppression_enabled` | `true` | 失败/超时边界临时冷却并换目标（`all_frontiers_suppressed_behavior: stay`） |
| `post_goal_settle_enabled` | `true` | 到点后等地图刷新一轮再选下一个边界 |

其余参数见 [config/explore_params.yaml](config/explore_params.yaml)。

## 状态话题

`/cerberus/explore/state`（`std_msgs/String`，JSON）：

```json
{"state":"exploring","clusters":3,"goal":true,"goal_x":0.0,"goal_y":0.0,
 "dist":0.0,"blacklist":0,"elapsed":37.5}
```

`state` 取值：
`wait_map`（尚未收到边界列表）/ `exploring`（探索中）/ `goal_sent`（Nav2 正在
执行目标）/ `finished`（上游判定无边界，收到 `/exploration_complete`）。
探针 `/status` 的 `explore` 字段直接透传，网页建图卡片按这些状态显示。

## 已知限制

- `goal_x` / `goal_y` / `dist` / `blacklist` 目前为占位 0（上游未作为稳定话题
  暴露；如需显示可给上游节点开 `--log-level debug` 并订阅
  `/explore/selected_frontier`）。
- 上游没有旧自研版 `finish_confirm_cycles` 的结束防抖；启动时依赖
  `mapping.launch.py` 的 `explore_delay`（44s，slam 已出图）和仿真
  `full.launch.py` 的 20s 延迟避免空图误判结束。
- 未支持模式切换暂停/撤销（旧版 `paused_mode`）；探索期间请保持在
  `waypoint` 模式，或直接用探针「停止建图」结束探索进程。
- 仿真验证覆盖了公寓四房间完整探索（231s，四房间+门洞全部建出）；实车
  仍未在 X5 上跑完整探索。
