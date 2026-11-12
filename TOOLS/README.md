# TOOLS

车上的诊断/实验工具。除了 `panel.py` 需要 `paho-mqtt`，其余只依赖 ROS 2 Humble。

| 文件 | 用途 |
|---|---|
| `verify_semantic.sh` | 视觉语义链路自检（进程 / 话题频率 / 点云稳定性） |
| `probe_depth.py` | 单个检测框内的深度有效点数与距离 |
| `view_semantic_cloud.py` | 终端 ASCII 俯视 `/semantic_obstacles` |
| `record_run.sh` | **一次实验录一个 bag**，带场景标签与参数快照 |
| `metrics.py` | **把 bag 算成指标**：卡死率 / 最小间距 / 急刹 / ID switch |
| `check_global_semantic.py` | **全局语义验收**：椅子进没进全局图、搬走后有没有鬼影 |
| `web/panel.py` | 网页控制台（跟随 / 巡逻 / 停止 / 急停 / 方向键人工控制） |

## 一条命令拉起全车

```bash
ros2 launch cerberus_bringup system.launch.py
# = bringup（车）+ monitor/remote_bridge（远程链路），monitor 延后 50s
```

常用变体：

```bash
ros2 launch cerberus_bringup system.launch.py use_task:=false      # 纯导航
ros2 launch cerberus_bringup system.launch.py with_bridge:=false   # 只遥测
ros2 launch cerberus_bringup system.launch.py broker_host:=192.168.1.10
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

## 全局语义接入验收

```bash
# 椅子放在走廊中间、且在相机视野内启动
python3 TOOLS/check_global_semantic.py --duration 20
```

- `[ OK ] 静态语义已进入全局代价地图` → 椅子进全局图了；
- `[FAIL] 覆盖率低于 80%` → 先查 `nav2_params.yaml` 里
  `semantic_static.obstacle_max_range` 是不是被照抄成局部的 1.5（会丢掉远处椅子）；
- `[FAIL] 格子目标消失后仍是高代价` → 把椅子拿走再看，仍有残留说明全局图留鬼影。

## 网页控制台

```bash
python3 TOOLS/web/panel.py --host 0.0.0.0 --port 8080 \
    --broker 127.0.0.1 --device cerberus_01
# 浏览器打开 http://<车IP>:8080
```

人工控制链路：网页 → MQTT `teleop.*` → `remote_bridge` → `cmd_vel_teleop`
→ `mode_manager`（teleop 模式）→ `cmd_vel_mux` → 底盘。
两边话题名必须一致，默认都是 `cmd_vel_teleop`。
