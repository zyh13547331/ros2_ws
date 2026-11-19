# 跟随 / Nav2 集成排障记录

记录 2026-11-12 现场调试中定位并修复的缺陷，每条都包含「现象 → 排查 → 根因 → 修复 → 验证」。
目的是让同类问题下次能 5 分钟内定位，而不是像这次一样耗掉一下午。

---

## 承载平台与基线

| 项 | 值 |
|---|---|
| 板卡 | Orange AI Pro 8 TOP（Ascend 310B，8 TOPS NPU） |
| CPU | 4 核，但厂商 cpuset `/CtrlCPU` 默认把用户态进程绑在 0-2，`nproc` 报 3 |
| CPU3 | 实测 `busy=0%`，可放开：`echo 0-3 > /sys/fs/cgroup/cpuset/CtrlCPU/cpuset.cpus` |
| load average | **空载基线 ≈ 18**（厂商 NPU/媒体驱动的 D 状态线程恒定计入），判读要看 `vmstat` 的 r / us / id |
| 单套栈稳态 | `r=4`、`us 56%`、`sy 8%`、`id 36%` |

正常话题频率：`/scan` 8.2Hz、`/cmd_vel_mux` 20Hz、`/cerberus/detections` 5~7Hz。
判读实时性看**抖动 std**（正常 <0.005），不是看 load。

---

## 故障 1：Nav2 跟随「有目标但车完全不动」（最关键）

### 现象

- `/cerberus/task/status` 持续 `following ... Nav2 规划跟随路径`
- `/cmd_vel_mux` 恒为 0，底盘反复 `RUN ↔ DISABLED(CMD_EXPIRED)`
- `/cerberus/mode/state` 显示 `follow`，感知层一切正常

### 排查

`/tmp/stack.log` 中反复出现：

```
[planner_server] Extrapolation Error looking up target frame:
  Requested time 1794486986.702794
  but the earliest data is at time 1794487013.247679
  when looking up transform from frame [odom] to frame [map]
[bt_navigator] Aborting handle. / Goal failed
```

关键点：**`Requested time` 始终是同一个数字**，而 `earliest data` 一直在增长。
说明 planner 反复用一个陈旧的时间戳查 TF。

### 根因

`follow_person._make_goal()` 里给目标打的是**发送时刻**的时间戳：

```python
goal.header.stamp = self.get_clock().now().to_msg()
```

这个 `PoseStamped` 被缓存进 `self._desired_goal` 并重发。目标稳定时
`_request_navigation()` 会因 `moved < goal_update_distance` 或
`interval` 不足而提前返回，goal 不再重建 → 时间戳定格在第一次发送的时刻。

Nav2 的 `transformPoseInTargetFrame` 用 `goal.header.stamp` 查 `map→odom`，
goal 存活几十秒后该时间就落在 tf buffer 之外，planner 每个 BT tick 都 abort。

### 修复

stamp 置 0（tf2 对 0 表示"取最新可用变换"，永不腐烂）：

```python
# _make_goal(): 不再赋 now()
# _send_desired_goal():
self._desired_goal.header.stamp.sec = 0
self._desired_goal.header.stamp.nanosec = 0
```

> 中途试过「重发时刷新成 now()」，**无效**——goal 只发一次时照样腐烂。
> 也试过「创建时不赋值」（隐含 0），被原有显式赋值覆盖。必须显式归零。

### 验证

`grep -c Extrapolation /tmp/stack.log` 从持续增长变为 **0**，
随后 preflight 出现 `max|vx|=0.280`、位移 0.275m。

---

## 故障 2：load 34→60、底盘数据全乱

### 现象

`load average` 一路涨到 60，但 CPU 只用了 45%；车不动、odom 乱跳、跟随时好时坏。

### 根因

**三套栈叠加**。实例数检查：

| 节点 | 实例数 |
|---|---|
| `astra_camera_node` | 3 |
| `bt_navigator` / `planner_server` / `controller_server` | 各 3 |
| `chassis_driver` | 2 |
| `ydlidar_ros2_driver` | 2 |

两个 `chassis_driver` 同时读 `/dev/ttyAMA2`，串口帧被互相撕碎——**这与 CPU 无关，
即使负载为 0 也会失败**。

### 修复

- `TOOLS/start_stack.sh`：启动前检查已有 `ros2 launch` / 残留 `chassis_driver`，命中即拒绝启动（逃生口 `FORCE_START=1`）
- `TOOLS/stop_stack.sh`：先 TERM `ros2 launch` 主进程（阻止 respawn），等 3 秒再清子节点

### 排查口诀

```bash
for n in chassis_driver astra_camera_no bt_navigator follow_person mode_manager; do
  printf "%-20s " "$n"; ps -eo comm --no-headers | grep -cx "$n"; done
```

必须全为 0 或 1。

---

## 故障 3：`ros2` CLI 全部超时

### 现象

`ros2 param get` 挂 46 秒后 `exit=124`，加 `--spin-time 30` 也一样；
但节点之间通信正常（车在跑、rclpy 能收到数据）。

`ros2 daemon start` 报 `Timed out waiting for daemon to become ready`。

### 根因

`ros2` CLI 依赖 daemon 缓存节点图；daemon 起不来时退化为直连发现，
在本板节点数量下超过 CLI 的默认等待时间。

### 修复

`TOOLS/sp_param.py`：用 rclpy 直接调节点的 `get_parameters`/`set_parameters`
服务（默认节点 `/cerberus_vision`，`--node` 可换），完全不经 daemon。
输出格式与 `ros2 param get` 一致，脚本里 `awk '/value is:/{print $NF}'` 即可解析。

```bash
python3 TOOLS/sp_param.py get confidence_threshold
python3 TOOLS/sp_param.py set infer_interval 3 --node /cerberus_vision
```

（历史：默认节点原为 `/semantic_projection`，该节点及 `record_run.sh` 的
ellipse 逻辑已随"商场导购"方向调整移除，见 `Ai` 分支。）

### 彻底修复（需停机）

```bash
bash TOOLS/stop_stack.sh
rm -f /dev/shm/fastrtps_*            # 曾有 145 个残留段
rm -f /run/user/1000/ros2-daemon*
ros2 daemon start
```

---

## 故障 4：slam_toolbox 定位「活着但不更新」

### 现象

`map→odom` 的 TF 时间戳冻结在 26 分钟前，`map→base` 查不到；
但 slam_toolbox 进程 CPU 15%，`STAT=Sl`，看起来在正常工作。

### 根因

`localization_slam_toolbox_node` 在扫描匹配持续失败时不更新位姿、也不报错。
匹配失败的原因是**车不在 posegraph 记录的位置附近**（同一房间，但换了位置），
它不像 AMCL 可以强制设定初始位姿。

### 修复

改用 AMCL，支持 `initial_pose` 和全局重定位：

```bash
bash TOOLS/start_stack.sh localization:=amcl \
  map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1029.yaml
# 不知道自己在哪时，触发全局定位后必须推车移动 1~2m 才会收敛
```

AMCL 全局定位服务：`/reinitialize_global_localization`（`std_srvs/srv/Empty`）。

---

## 故障 5：preflight 两类误判

| 误判 | 原因 | 修复 |
|---|---|---|
| `map->base` 偶发 FAIL | 单次 `lookup_transform(0.3s)`，慢系统上误判率高 | 改 5 次重试 × 1 秒 |
| 「原地转向」被判成「底盘不动」 | 只检查 `linear.x` 和位移，转向时两者都≈0 | 补 odom 的 `angular.z` 反馈，三者全 0 才判失败 |

---

## 当前数据现状（如实）

场景 `crossing_lane`，单人横穿，60 秒/次。

| 组 | `dist_total` | `stuck_ratio` | `min_clearance` | `brake` | `id_switch` | 备注 |
|---|---|---|---|---|---|---|
| Ours | 4.000 | 0.054 | 0.108 | 2 | 71 | 有效样本 1 个 |
| baseline | 5.370 | 0.035 | 0.141 | 3 | 26 | 有效样本 1 个 |
| baseline | 1.631 | 0.195 | 0.104 | 2 | 39 | 部分有效 |
| Ours | 0.035 | — | — | — | — | NO_MOTION，作废 |

**样本量不足以支撑任何比较结论。** 现有数据中 baseline 各项均不劣于 Ours。

### 为什么椭圆可能没生效

椭圆半长轴依赖「同一 `track_id` 的帧间位移」。实测 `id_switch = 71 次/60s`
（约 1.2 次/秒），速度估计频繁清零，触发 `ellipse_min_speed: 0.15` 回退，
椭圆在大部分时间里退化为固定圆盘——此时 A/B 两组实际是同一个系统。

`byte_tracker` 自身关联率是好的（`1 检测 / 1 已关联`），
`id_switch` 高的诱因是画面内同时存在 2~3 条轨迹（人 + 误检的 tv monitor / chair / oven），
`metrics.py` 取「方位最接近 0 的目标」时会在它们之间来回切换。

---

## 已知未解决问题

| 问题 | 影响 | 优先级 |
|---|---|---|
| `id_switch` 高 | 椭圆退化，A/B 无差异 | 高 |
| `/scan` 偶发 `observation buffer has not been updated` | 局部代价地图短暂空 | 中 |
| `ydlidar` 偶发 `Checksum error` / `Fail to get baseplate device information` | `/scan` 抖 | 中（硬件层） |
| 无仿真环境、无相机标定流程 | 换硬件/场景需重新调参 | 低（长期） |
| 室外链路为零（无 GPS 融合、无 navsat_transform） | 论文不能声称「室内外」 | — |

---

## 判断实时性 / 健康度的正确方法

```bash
uptime                                  # load 参考，注意基线偏置 ≈18
vmstat 2 3                              # 看 r、us/sy、id，这才是真实负载
ps -eo pid,etimes,comm --no-headers | grep -E 'chassis_driver|follow_person'
ps -eo comm --no-headers | grep -cx chassis_driver    # 必须为 1
```

`load` 高但 `r` 小、`id` 高 → 是 D 状态驱动线程的假象，不是真的忙。
