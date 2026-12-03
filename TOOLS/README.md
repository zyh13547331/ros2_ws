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

### 手机端 `/m`

同一端口另有一个单屏手机页，给"只带手机到现场"用：

```text
http://100.103.205.8:8080/m
```

顶栏两个页签，**互斥**：驾驶页拉视频、建图页拉地图，绝不同时。视频是
MJPEG 持续推流（每帧几十 KB），走 4G 时是流量和电量的大头；地图一张
7～20KB、渲染 35～110ms，便宜得多。

**驾驶页**（视频 + 方向键 + 急停，全部在一屏内、不用滚动）：

- **视频**：320x240@8fps 的 MJPEG（4G 下优先流畅），尾部丢帧，延迟有上界。
  视频走面板同源反代 `/cam`，所以 https 装 PWA 时也不会被混合内容拦成黑屏。
- **方向键**：3×3 宫格八方向（含四个斜向），按住即全速、松手立刻 0 速度并退出接管；
  三档速度。手指按住后可以滑到相邻方向，不用抬起来重按。斜向速度乘 0.707，
  否则线速度与角速度同时拉满会比直线快 1.41 倍。
- **急停**：右下角点一下就停；解除要长按 1 秒，防误触。
- **启动整机**：整机栈没起时盖住方向键，就地一键起栈（走探针
  `/probe/stack/start`），不用 SSH。语音也在这套栈里，栈不起就喊不醒。

**建图页**（地图为主，控制退到三个按钮）：

- 地图走 `/probe/map.png`：双指缩放、单指平移、双击复位。默认 `scale=2`
  （实测 35ms/7KB），放大到 1.6x / 3x 以上自动升到 `scale=3/4`，避免 Retina 上糊。
- 车标是独立 canvas 图层，按 `/probe/map/meta` 的 map 系位姿画，与 PNG 共用
  同一套 y 翻转，所以不会和地图错开。
- 状态条显示：地图尺寸、已知面积/占比、板子内存/负载/温度（`/api/sys` 直接
  读 `/proc` 和 thermal，不经探针）。
- 建图中位姿连续 8 秒不动会提示「可能卡住」，不用一直盯屏。
- 四个动作：**手动扫**、**自主扫**、停止、保存。
  - **手动扫**：`task_mode:=teleop`，车不动等你开。建图页会浮出左下的八方向键和
    右急停（半透明盖在地图上），边走边看地图。
  - **自主扫**：`task_mode:=waypoint` + `explore:=true`，车自己按未探索边界开，
    人只看进度。
- 注意一个坑：建图会 `systemctl stop cerberus-stack`，`stack_active` 变 false，
  但 `mapping.launch` 自带任务层，MQTT 遥控链路仍然可用。所以方向键门禁是
  `stackUp() || S.mapping`，同时建图中要**压住**「整机未启动」遮罩，
  否则手动建图时方向键会被盖住点不到。

诚实提醒：地图原生只有 `0.05 m/px`，358×237 的一张图信息量就那么多，
放大是"看得清"不是"看得多"；竖屏时横向地图受宽度限制只能近似 1:1，
要看整片区域横过来更宽裕。

抽屉（右上角 `⋯`）里是低频操作：任务模式、导航目标点、视频画质、
人工播报、停止整机。

装成 App：PWA 安装和屏幕常亮都需要 HTTPS，用
`tailscale serve https / http://127.0.0.1:8080`（或 cloudflared 隧道）访问，
浏览器菜单「添加到主屏幕」后即为全屏、无地址栏。

注意页面里的急停是逻辑急停（`safety.estop`），不是安全回路；车上仍需
物理急停。网络断了车端 0.5s 看门狗会自己停。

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