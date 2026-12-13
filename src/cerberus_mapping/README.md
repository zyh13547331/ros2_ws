# cerberus_mapping

建图（SLAM）配置包。纯配置 + launch，无自有节点：起 slam_toolbox 或
cartographer，配 RViz，管理地图文件。

## 启动

```bash
# 推荐从网页操作（会自动与整机栈互斥、恢复）；命令行方式必须先：
sudo systemctl stop cerberus-stack

ros2 launch cerberus_mapping mapping.launch.py backend:=slam_toolbox use_task:=true task_mode:=teleop
ros2 launch cerberus_mapping mapping.launch.py backend:=slam_toolbox explore:=true    # 自主探索
```

## launch 参数（实测默认值）

| 参数 | 默认 | 说明 |
|---|---|---|
| `backend` | cartographer | `slam_toolbox`（可保存/重定位，推荐）或 `cartographer`（畸变更好） |
| `use_task` | false | 起任务层；**要网页遥控建图必须开**，配 `task_mode:=teleop` |
| `task_mode` | idle | 建图遥控用 teleop；自主探索隐含 waypoint |
| `explore` | false | 自主探索（frontier）；隐含 `use_task:=true` + waypoint + `use_nav:=true` |
| `use_nav` | false | 额外拉起 Nav2（在线 slam 模式，map->odom 由 slam 发） |
| `with_monitor` | **true** | 起 MQTT 监控链路（monitor_node + remote_bridge）。**遥控靠它**，缺了就只有任务层、网页按方向车不动 |
| `with_bridge` | true | 起 remote_bridge（命令下行）；false 时只有遥测上行，收不到遥控 |
| `web_video` | true | 起 mjpeg_relay（面板 MJPEG 视频源，端口 8090）；遥控没画面等于闭眼开车 |
| `web_video_host` | 127.0.0.1 | 视频服务默认只监听本机，由面板同源反代；仅可信网络需直连时才设 `0.0.0.0` |
| `use_ekf` | true | 轮速+IMU 融合 |
| `rviz` | false | 车上一般不开 |
| `slam_only` | false | 只起 slam，不起底盘/雷达 |
| `stagger` | true | 分步上电 |
| 各 delay | 底盘 6 / 雷达 12 / EKF 18 / 任务 20 / slam 24 / 监控 26 / Nav2 30 / 探索 44 / rviz 30 | 顺序约束见下 |

**顺序约束**：Nav2 的 `global_costmap` 在 activate 时无限等 `map` 坐标系，所以
`nav_delay` 不能早于 `slam_delay`；探索节点要等 Nav2 active，所以 `explore_delay`
最晚。

完整建图栈会启动 YDLIDAR，并启用底盘侧失流锁存停车（3 秒无 `/scan` 即停）。
雷达恢复后需人工清除急停；`slam_only:=true` 不启动底盘和雷达。

**遥控链路**（建图时网页人工接管的完整路径，少一环车就不动）：

```
网页 /api/teleop -> MQTT teleop.cmd -> remote_bridge -> /cmd_vel_teleop
  -> mode_manager(teleop) -> /cmd_vel_mux -> chassis_driver
```

所以 `use_task:=true`（底盘改订 `cmd_vel_mux`）、`task_mode:=teleop`、
`with_bridge:=true` 三者缺一不可。

## 地图文件

`maps/` 下三种格式，**不能互换**：

| 文件 | 产生者 | 用途 |
|---|---|---|
| `*.pgm` + `*.yaml` | slam_toolbox serialize / cartographer | Nav2 `map_server` / amcl 用 |
| `*.posegraph` + `*.data` | slam_toolbox | 继续建图/重定位（保留优化图） |
| `*.pbstream` | slam_toolbox（序列化流） | 同上，新一点的存储方式 |

保存地图（网页「保存」按钮 = `save_map.py`）会同时写 `.pgm/.yaml` 与
`.posegraph/.data`，两套都留。

## 配置

| 文件 | 说明 |
|---|---|
| `config/slam_params.yaml` | slam_toolbox 参数（分辨率、阈值、loop closure） |
| `config/cerberus_2d.lua` | cartographer 2D 配置 |
| `rviz/` | 建图视图配置 |

## 注意

- 建图与整机栈**互斥**：都要占雷达串口和 odom TF。探针（`cerberus_probe_cpp`）
  的建图接口会自动 stop/start `cerberus-stack.service`，手动命令行要自己停。
- `backend` 与 `stamp_mode`/`fixed_resolution` 等高级项必须匹配，通常不要手改。
