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
| `ota/` | **X5 远程升级**：发布包打包、板端升级/回滚执行器 |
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

目录构成（2026-12-14 清理后，旧演示链路脚本已删除）：

| 文件/目录 | 用途 |
|---|---|
| `panel.py` | 面板后端：静态托管 + MQTT 桥 + `/probe/*` 反代 |
| `ui/` | 静态前端（`index.html` / `mobile.html` / `assets/*` / `sw.js`） |
| `dial_4g_qmi.sh` | 4G 拨号（EC20F） |
| `reset_4g.sh` / `prefer_wifi.sh` / `test_4g_tailscale.sh` | 网络故障处理 |
| `debug/` | 语音/音频/云端网关的临时调试脚本 |

整机栈的启停 `TOOLS/stack/`，不要再用 `web/` 下的演示脚本。

```bash
python3 TOOLS/web/panel.py --host 0.0.0.0 --port 8080 \
    --broker 100.103.205.8 --device cerberus_01
# 桌面控制台  http://100.103.205.8:8080
# 手机遥控    http://100.103.205.8:8080/m
```

### 远程升级（X5 ROS2）

开发机打包：

```bash
./tools/cerberus.sh cross
python3 TOOLS/ota/make_release.py          # 产物在 releases/
```

板端升级走 panel：

```bash
# 查看状态/当前版本
curl -s http://<车IP>:8080/api/ota/status
# 上传包后触发
curl -s -X POST 'http://<车IP>:8080/api/ota/upload?filename=xxx.tar.gz' \
    --data-binary @releases/cerberus-xxx-aarch64.tar.gz
curl -s -X POST http://<车IP>:8080/api/ota/start \
    -H 'Content-Type: application/json' -d '{"archive":"upload-....tar.gz"}'
```

升级器会停栈、备份、逐文件校验替换、启动探针和整栈并做健康检查；失败
自动回滚到升级前版本。地图/点位、`astra_camera` 等板端原生包不会被覆盖。
详细说明见 [`ota/README.md`](ota/README.md)。

### 前端结构

`panel.py` **只做后端**（静态托管 + MQTT 桥 + `/probe/*` 反代），页面全部在
`TOOLS/web/ui/` 下，改样式/交互不用再动 Python 字符串：

```text
TOOLS/web/ui/
  index.html          桌面控制台（6 个页签）
  mobile.html         手机单屏遥控（驾驶 / 建图 两页互斥）
  m.webmanifest       PWA 清单
  sw.js               Service Worker（只缓存外壳，接口不缓存）
  icon.svg            图标
  assets/
    app.css           设计令牌 + 通用组件（卡片/按钮/药丸/表单/Toast）
    desktop.css       桌面布局（左控制栏 + 右工作区）
    mobile.css        手机布局（一屏不滚动 + 底部抽屉）
    core.js           DOM/API/状态总线/ACK/轮询/页签
    video.js          MJPEG 播放器 + 360° 激光距离环 + 盲区条
    teleop.js         键盘/八方向 pad/速度档/急停（长按解除）
    map.js            2D 地图（图层分离、点击选点、缩放、POI、初始位姿）
    desktop.js        桌面页装配
    mobile.js         手机页装配
```

要改前端：直接改 `ui/` 下的文件，浏览器刷新即可。静态资源地址带
`?v=<指纹>` 且发 `Cache-Control: immutable`，HTML 发 `no-cache`，所以
改完不用清浏览器缓存。文件指纹由 `panel.py` 的 `stamp_html()` 计算，
是 ui 目录所有文件的 mtime+size 哈希，**改任何前端文件都会自动变**。

> 历史：早期 `panel.py` 内嵌了整页 HTML/CSS/JS（单文件 243KB）。现已拆分为
> `panel.py`（纯后端）+ `ui/`（静态前端），内嵌版本与配套的 `.bak` 已删除。

### 桌面端 `/`

左栏常驻「任务模式 / 人工控制 / 安全 / 语音」，右栏是六个可切换工作区：

| 页签 | 内容 |
|---|---|
| 视野 | MJPEG 视频 + 激光距离环 + 三路超声波、位姿速度、机器人状态、板载资源 |
| 建图与地图 | 地图（全屏/缩放/选点）、建图启停保存、命名点位增删、初始位姿下发 |
| 状态 | 完整遥测 / 底盘 / 网络与系统 三张明细表 |
| 功能健康 | 逐模块红黄绿灯（判据是「最后一条数据什么时候到的」） |
| 模块与系统 | 模块开关、整机启停、ROS 节点/话题/服务清单 |
| 回执与事件 | ACK / Event / 任务状态原始流水 |

关键交互约定（都是踩过的坑，改前端时不要「优化」掉）：

- 遥控必须走 `POST /api/teleop {vx, wz, ensure:true}`。`ensure` 让后端在同一条
  MQTT 连接里紧跟着 `teleop.enable` 发 `teleop.cmd`；浏览器分两次 HTTP 会多
  一个往返，超过车端 0.5s 看门狗后第一帧就被判 `NEED_ENABLE`（表现为「按了没反应」）。
- 松手必须发 `(0,0)` 再发 `teleop.disable`，否则车会保持最后速度。
- `HTTP 200` 只代表消息进了 broker；**接管是否生效只能看 ack**。
- 视频必须走同源 `/cam`。直连 `:8090` 在 HTTPS/PWA 下会被判混合内容，表现为永久黑屏。
- 视频不用 `<img src=mjpeg>`，而是自己 fetch 流、只解最新一帧，否则积压会让延迟无界增长。

### 手机端 `/m`

同一端口另有单屏手机页，给「只带手机到现场」用。顶栏两个页签，**互斥**：
驾驶页拉视频、建图页拉地图，绝不同时。视频是 MJPEG 持续推流（每帧几十 KB），
走 4G 时是流量和电量的大头；地图一张 7～20KB，便宜得多。

**驾驶页**（视频 + 八方向 + 急停，一屏内不滚动）：

- **视频**：三档画质（省流 320×240@8fps / 标准 480×360@12 / 高清 640×480@20），
  尾部丢帧，延迟有上界。同源 `/cam` 反代，https 装 PWA 也不会黑屏。
- **八方向 pad**：3×3 宫格，含四个斜向，按住即走、松手立刻 0 速度并退出接管；
  斜向乘 0.707（否则线速度与角速度同时拉满会比直线快 1.41 倍）。
- **急停**：视频右上角点一下就停；解除要长按 1 秒，防误触。

**建图页**：

- 地图双指缩放 / 单指平移 / 双击复位；缩放改的是布局尺寸而不是 CSS transform，
  所以放大后位图仍然清晰。
- 车标、点位、初始位姿都是独立 canvas 图层，按 `/probe/map/meta` 的 map 系位姿
  高频跟随，地图 PNG 只在内容变化时重下。
- 状态条：地图尺寸、覆盖范围、探索状态、板子内存。
- 四个动作：开始建图 / 停止 / 保存 / 全屏。

**底部抽屉**（右上角 `⋯`）：任务模式、导航目标、视频画质、人工播报、
急停、整机启停、跳转桌面版。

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