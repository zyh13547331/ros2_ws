# cerberus_navigation

定位与导航配置包。纯配置 + launch，无自有节点：EKF（robot_localization）
融合里程计，Nav2 负责全局规划、局部避障、速度平滑。

## 启动

```bash
ros2 launch cerberus_navigation ekf.launch.py
ros2 launch cerberus_navigation navigation.launch.py map:=/path/to/map.yaml
# 通常由 bringup.launch.py include，不单独起
```

`navigation.launch.py` 参数：`use_sim_time`(false)、`autostart`(true)、
`map`(空)、`localization_delay`(0.0)、`navigation_delay`(8.0)、
`use_respawn`(true)、`bond_timeout`(15.0)、`bond_respawn_max_duration`(30.0)。

> `navigation_delay` 是「导航链内部再错峰」的量，让 map->odom 先存在，
> 否则 planner_server 会卡在 activate。bringup 的 20s + 这里的 8s 是叠加的。

## 配置

| 文件 | 说明 |
|---|---|
| `config/ekf_params.yaml` | EKF：轮速提供平移、IMU 提供航向；发布 odom->base_footprint |
| `config/nav2_params.yaml` | Nav2 全套（差分/全向底盘用） |
| `config/nav2_params_rolling.yaml` | rolling footprint 版本 |

## 代价地图层次

- `local_costmap`：雷达 + 深度语义障碍（`semantic_projection` 转来的点云/障碍）
- `global_costmap`：静态地图 + 雷达 + 语义障碍
- 语义障碍插件挂在 `cerberus_vision_cpp/semantic_projection_node` 的输出上，
  补二维雷达看不到的低矮区域。关掉视觉（`use_vision:=false`）时这两层退化
  为纯雷达。

## 速度出口

Nav2 输出 `cmd_vel`。启用任务层时 `cmd_vel` 由 mode_manager 的 waypoint/follow
源接管，Nav2 的速度经仲裁器转发，**不要让 Nav2 直写底盘**。

## bond / respawn

`use_respawn:=true` 配 `bond_timeout`：节点崩溃后自动重启并等待重连
（`bond_respawn_max_duration` 是上限）。这几条会作为 global 参数传给本文件
创建的所有节点，没声明它们的节点自行忽略，无害。

## 历史

本包原来是 ament_python（只为让 colcon 认它），2026-11 改为 ament_cmake
纯配置包（只 install `launch config behavior_trees`）。`behavior_trees/` 是
Nav2 的行为树 XML。
