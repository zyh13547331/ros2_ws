# TOOLS

车上的诊断/实验工具。除了 `panel.py` 需要 `paho-mqtt`，其余只依赖 ROS 2 Humble。

| 文件 | 用途 |
|---|---|
| `record_run.sh` | **一次实验录一个 bag**，带场景标签与参数快照 |
| `metrics.py` | **把 bag 算成指标**：卡死率 / 最小间距 / 急刹 / ID switch |
| `inspect_run.py` | 展开单个 bag 的逐帧细节（`metrics.py` 汇总异常时深挖） |
| `preflight.py` | 录制前的链路自检，不通过则中止 `record_run.sh` |
| `sp_param.py` | 不经 daemon 直接改/读节点参数（录基线时关椭圆用） |
| `fake_person.py` | 注入假人目标，调跟随模式 |
| `topic_once.py` | 读一次任意话题 / 测频率 |
| `chassis_check.py` | 底盘现场检查：`diag` 看诊断、`ramp` 扫速度测死区/左右对称、`move` 走一段、`estop` 验急停 |
| `sensor_check.sh` / `start_stack.sh` / `stop_stack.sh` / `reset_stack.sh` | 传感器与整机栈运维 |
| `web/panel.py` | 网页控制台（任务模式 / 方向键人工控制 / 急停 / 建图起停与地图管理 / 系统总览） |
| `web/ros_probe.py` | 只在车上跑的 ROS 探针：渲染 `/map` 预览、起停 `mapping.launch.py`、保存/列出/删除地图、枚举节点/话题/服务。监听 127.0.0.1:8095，panel 经 `/probe/*` 反代 |
| `web/dial_4g_qmi.sh` | **4G 拨号**（EC20F + 电信 ctnet）。`--diag` 只诊断；幂等，已有 PDP 时只重配网卡 |
| `web/reset_4g.sh` | 4G QMI 端点 hangup 修复：代理模式 → USB 软复位 → 重试 |
| `web/prefer_wifi.sh` | 强制 wlan0 metric 600 / wwan0 metric 700，防 4G 抢默认路由断远程 |
| `web/test_4g_tailscale.sh` | 验证"只走 4G 时 Tailscale 固定 IP 仍可达"，退出自动恢复路由 |

> 已完成验收的一次性调试脚本（底盘测速、语义避障验收、网页/4G 排查残留）
> 移到 `_archive/`，需要时从那里取回。

## 一条命令拉起全车

```bash
ros2 launch cerberus_bringup_cpp system.launch.py
# = bringup（车）+ monitor/remote_bridge（远程链路），monitor 延后 50s
```

常用变体：

```bash
ros2 launch cerberus_bringup_cpp system.launch.py use_task:=false      # 纯导航
ros2 launch cerberus_bringup_cpp system.launch.py with_bridge:=false   # 只遥测
ros2 launch cerberus_bringup_cpp system.launch.py broker_host:=192.168.1.10
```

## 做一次可对比的实验

```bash
# 1. 录椭圆版
bash TOOLS/record_run.sh corridor_narrow

# 2. 录圆盘基线（同一条链路，只把椭圆关掉，保证可比）
bash TOOLS/record_run.sh corridor_narrow_baseline --baseline

# 3. 算指标（可批量）
python3 TOOLS/metrics.py 'runs/corridor_narrow*' --csv runs/metrics.csv
```

指标口径写在 `metrics.py` 顶部，引用数字时请连口径一起引用。

## 网页控制台

```bash
python3 TOOLS/web/panel.py --host 0.0.0.0 --port 8080 \
    --broker 100.103.205.8 --device cerberus_01
# 浏览器打开 http://100.103.205.8:8080
```

人工控制链路：网页 → MQTT `teleop.*` → `remote_bridge` → `cmd_vel_teleop`
→ `mode_manager`（teleop 模式）→ `cmd_vel_mux` → 底盘。

### 建图与地图管理

「建图 / 地图」卡片走本机探针 `ros_probe.py`（`demo_web.sh` 已自动拉起，只监听
127.0.0.1）。开始建图 = `mapping.launch.py backend:=slam_toolbox use_task:=true
task_mode:=teleop`（带任务层，所以网页方向键能直接遥控建图）；保存调
`save_map.py` 同时写 `.pgm/.yaml` 与 `.posegraph/.data`。「系统总览」卡片列出
全部节点/话题/服务与雷达/里程计/相机频率。探针不在时这两张卡片显示未连接，
不影响网页遥控/遥测（MQTT 链路独立）。手动起探针：

```bash
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
python3 TOOLS/web/ros_probe.py --port 8095      # 加 --read-only 则禁起停/保存/删除
```
两边话题名必须一致，默认都是 `cmd_vel_teleop`。
