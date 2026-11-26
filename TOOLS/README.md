# TOOLS

车上的诊断 / 实验 / 运维工具。除网页相关的 `panel.py` 依赖 `paho-mqtt` 外，
其余只依赖 ROS 2 Humble。

## 目录

按用途分类，一个目录一件事：

| 目录 | 用途 |
|---|---|
| `stack/` | **启停运维**：拉起/停止/复位整栈、录制实验、传感器检查 |
| `bench/` | **A/B 台架**：Python vs C++ 的等价性与 CPU 对比（不会让真车动） |
| `check/` | **检查诊断**：底盘现场检查、录制前预检、bag 指标、话题与参数工具 |
| `test/` | **测试夹具**：假人注入器、检测框固定数据 |
| `web/` | **网页与远程**：控制台、视频、4G 拨号 |
| `migrate_x5/` | X5 迁移脚本（独立成套） |
| `_archive/` | 已验收的一次性脚本，需要时取回 |

### stack/

| 文件 | 用途 |
|---|---|
| `start_stack.sh` | 后台拉起整栈，日志 `/tmp/stack.log`，SSH 断开不退出 |
| `stop_stack.sh` | 优雅停止整栈（含 launch 遗弃的孤儿子进程） |
| `reset_stack.sh` | 彻底清理现场：杀节点 + 清 DDS 共享内存（`--deep` 更狠） |
| `record_run.sh` | 一次实验录一个 bag，带场景标签与参数快照 |
| `sensor_check.sh` | 相机 / 雷达 / 4G 可用性与设备映射检查 |

### bench/

| 文件 | 用途 |
|---|---|
| `follow_ab_run.sh` | 跟随节点 A/B 自动比对（同一合成输入跑两版再逐项比） |
| `follow_ab.py` | 跟随台架本体，全隔离话题 + 合成传感器 |
| `mode_ab.py` | mode_manager A/B 台架，21 项观察点 |
| `mode_cpu.py` | mode_manager 空转 CPU 对比 |
| `chassis_cpu_bench.py` | 底盘驱动 Python/C++ CPU 对比 |
| `chassis_cpp_e2e.py` | pty 假底盘端到端自检（收/发帧、频率、急停、watchdog） |

> 这几个台架是当初做 Python→C++ 移植时验证等价性的工具，全部用隔离话题名，
> 跑起来不影响真车。留着的意义是：以后改动这些节点可以快速回归。

### check/

| 文件 | 用途 |
|---|---|
| `chassis_check.py` | 底盘现场检查：`diag` 诊断、`ramp` 扫速度测死区/左右对称、`move` 走一段、`estop` 验急停 |
| `preflight.py` | 录制前 3 秒预检，不通过则中止 `record_run.sh` |
| `metrics.py` | 把 bag 算成一行可对比指标：卡死率 / 最小间距 / 急刹 / ID switch |
| `inspect_run.py` | 展开单个 bag 的逐帧细节（`metrics.py` 汇总异常时深挖） |
| `sp_param.py` | 不经 daemon 直接读写节点参数（录基线时关椭圆用） |
| `topic_once.py` | 读一次任意话题 / 测频率 |

### test/

| 文件 | 用途 |
|---|---|
| `fake_person.py` | 注入假人目标，调跟随模式 |
| `_dets_fixture.json` | 固定的检测框输入，用于 byte_tracker 回归对拍 |

## 一条命令拉起全车

```bash
ros2 launch cerberus_bringup_cpp system.launch.py
# = bringup（车）+ monitor/remote_bridge（远程链路），monitor 延后 50s

# 或走后台脚本（SSH 断开也不退）
bash TOOLS/stack/start_stack.sh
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
bash TOOLS/stack/record_run.sh corridor_narrow

# 2. 录圆盘基线（同一条链路，只把椭圆关掉，保证可比）
bash TOOLS/stack/record_run.sh corridor_narrow_baseline --baseline

# 3. 算指标（可批量）
python3 TOOLS/check/metrics.py 'runs/corridor_narrow*' --csv runs/metrics.csv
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

「建图 / 地图」卡片走本机探针。探针已从 Python 移植为 C++
（`cerberus_probe_cpp/ros_probe_cpp`，只监听 127.0.0.1:8095），由
`cerberus-probe.service` 常驻，panel 经 `/probe/*` 反代。

开始建图 = `mapping.launch.py backend:=slam_toolbox use_task:=true
task_mode:=teleop`（带任务层，所以网页方向键能直接遥控建图）；保存调
`save_map.py` 同时写 `.pgm/.yaml` 与 `.posegraph/.data`。「系统总览」卡片列出
全部节点/话题/服务与雷达/里程计/相机频率。探针不在时这两张卡片显示未连接，
不影响网页遥控/遥测（MQTT 链路独立）。手动起探针：

```bash
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
ros2 run cerberus_probe_cpp ros_probe_cpp --port 8095   # 加 --read-only 则禁起停/保存/删除
```

### 4G

| 文件 | 用途 |
|---|---|
| `web/dial_4g_qmi.sh` | **4G 拨号**（EC20F + 电信 ctnet）。`--diag` 只诊断；幂等，已有 PDP 时只重配网卡 |
| `web/reset_4g.sh` | 4G QMI 端点 hangup 修复：代理模式 → USB 软复位 → 重试 |
| `web/prefer_wifi.sh` | 强制 wlan0 metric 600 / wwan0 metric 700，防 4G 抢默认路由断远程 |
| `web/test_4g_tailscale.sh` | 验证「只走 4G 时 Tailscale 固定 IP 仍可达」，退出自动恢复路由 |

两边话题名必须一致，默认都是 `cmd_vel_teleop`。