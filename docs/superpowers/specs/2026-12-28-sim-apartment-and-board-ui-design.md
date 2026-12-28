# 仿真公寓场景 + 复用板端 Web UI 设计（2026-12-28）

## 意图与为什么

现有仿真场景是 6m×6m 空盒子 + 2 根柱子，演示观感太单调；自研 8765 控制台
功能少于实车板端 UI。用户选了方案 A：把 `sim/` 场景升级成正常公寓布局，
并在仿真里**原样复用**板端 `TOOLS/web/panel.py` + `TOOLS/web/ui/`，保留
8765 新手台作为语音/一键演示辅助入口。

## 目标

1. `sim/world/cerberus_sim_apartment.world`：10m×7m 一室一厅一厨一卫，含
   墙、门洞、地板分区、家具、颜色/材质和少量灯光，Gazebo GUI 明显更像房间。
2. 仿真可直接打开板端 UI（`http://127.0.0.1:8080/` 与 `/m`）：视角/视频/
   遥控/模式/急停/导航目标/地图/状态/健康/日志能用；OTA、4G、配置写入等
   板端专属功能在仿真里不可用，页面可空但不得崩。
3. `run_demo.sh` 一键启动：Gazebo GUI + 全链路 + 板端 UI(8080) + 新手台(8765)，
   自动打开 8080；`Ctrl+C` 干净退出。
4. 车外观做轻量 sim-only 装饰（不改 `src/`、不改碰撞/关节/传感器位姿）。
5. 回归、导航测试按新场景更新并全部通过，README 同步。

## 非目标 / 约束

- 不改 `src/` 任何文件；不改 `TOOLS/web/panel.py`、`TOOLS/web/ui/*`（原样复用；
  缺的 `paho-mqtt` 由 `sim/` 内兼容层提供）。
- 不安装 root/apt 依赖；`/usr/bin/python3` 可用；只改 `sim/`、`docs/`。
- 不追求照片级渲染：只加静态简单几何和少量点光源，避免 GUI 软件渲染更慢。
- 家具仅静态障碍；机器人仍是原 URDF 尺寸（0.40×0.21×0.17m，含履带宽 0.384m，
  Nav2 footprint 半长 0.20/半宽 0.192，inflation 0.34/0.38，雷达 0.22m 高）。

## 方案选择

- **A（已选）**：升级场景 + 原样复用板端 UI（`sim/` 提供 paho 兼容层 + 启动
  包装脚本）+ 保留 8765 助手。与实车界面一致，`TOOLS/` 零改动。
- B：升级场景 + 自研 8765 仿板端界面。维护两套 UI，不采用。
- C：只换场景不动 UI。不满足界面诉求，不采用。

## 场景布局（map 坐标 = 世界坐标，机器人出生点 (0,0) 朝 +x）

- 外框：x ∈ [-5, 5]，y ∈ [-3.5, 3.5]，外墙厚 0.12、高 2.2（不封顶，俯视可看）。
- 分区：
  - 客厅（西南）：x ∈ [-5, 0.9]，y ∈ [-3.5, 1.3]，含沙发、茶几、地毯、电视柜+电视、
    书架/边柜、落地灯、绿植。
  - 厨房/餐厅（东南）：x ∈ [0.9, 5]，y ∈ [-3.5, 1.3]，含 L 形橱柜、水槽、灶台、
    冰箱、餐桌 + 椅子。
  - 卧室（西北）：x ∈ [-5, 0.5]，y ∈ [1.3, 3.5]，含床、床头柜、衣柜、地毯。
  - 卫生间（东北）：x ∈ [0.5, 5]，y ∈ [1.3, 3.5]，含马桶、洗手台+镜子、淋浴区、
    洗衣机。
  - 地板：客卧木色、厨卫浅色瓷砖感（薄板分色，避免 z-fighting）。
- 内墙/门洞：
  - 客厅↔厨房隔墙 x=0.9（y -3.5..1.3），门洞 y ∈ [-0.6, 0.6]（宽 1.2m）。
  - 南/北隔墙 y=1.3（x -5..5）：卧室门洞 x ∈ [-2.5, -1.5]（1.0m），
    卫生间门洞 x ∈ [2.3, 3.3]（1.0m），其余为墙。
  - 卧室↔卫生间隔墙 x=0.5（y 1.3..3.5）。
  - 所有门洞净宽 ≥1.0m（机器人需通过；inflation 0.38 下中心线仍有零代价区）。
- 必须保持的净空（避免撞现有测试路径）：
  - 出生点 (0,0) 半径 ≥0.7m 内无家具/墙；+x 方向直线 ≥1.6m 净空（穿过客厅→厨房
    门洞），保证底盘闭环、follow、task smoke 等前进用例通过；默认 person 点
    (1.5,0.0) 附近净空。
  - 到卧室门、卫生间门中心线路径净宽 ≥0.8m。
- 实现在 `sim/world/cerberus_sim_apartment.world`；用 `sim/scripts/gen_apartment_world.py`
  从紧凑布局表生成并提交两者（便于后续调布局和自动算净空），`sim/setup.py` 安装。
- 三个 launch 默认 world 指向新公寓；旧 `cerberus_sim_room.world` 保留可通过
  `world:=...` 选回。
- 加入 2~3 个无阴影点光源 + 环境光；若 GUI 明显变慢则减灯。

## 车外观装饰（sim-only）

新增 `sim/urdf/cerberus_sim_appearance.xacro`，由 `sim/urdf/cerberus_sim.xacro`
include；向 `base_link` 挂 fixed 纯 visual 装饰件（无 collision、无 inertial 影响）：
车身侧裙/前保险杠色块、顶盖装饰条、雷达底座罩、摄像头环、状态灯条。不改原
URDF 尺寸/碰撞/惯性/传感器位姿；所有用到车模型的测试需保持通过。

## 板端 UI 复用

- 现状：`TOOLS/web/panel.py` 仅缺 `import paho.mqtt.client as mqtt`，其余为标准库；
  用到 paho 的 API 仅限：`Client(client_id, clean_session)` / `CallbackAPIVersion.VERSION2`、
  `username_pw_set`、`on_connect/on_disconnect/on_message`、`reconnect_delay_set`、
  `connect_async`、`loop_start`、`subscribe(topic, qos)`、`publish(topic, payload, qos)`
  返回带 `.rc` 的对象。仿真已具备：mini broker(1883，支持 CONNECT/SUBSCRIBE 通配/
  PUBLISH QoS0/1/PUBACK/PING)、`remote_bridge`(device `cerberus_01`, prefix `cerberus`,
  cmd_vel_teleop, mode waypoint)、`monitor_node`(telemetry/task_status)、视频 8090、
  探针 8095（`/map/meta` `/map.png` `/poi.json` `/pose` 等）。
- 新增 `sim/vendor/paho/mqtt/__init__.py` + `client.py`：最小兼容 paho 的 MQTT 客户端
  （标准库 socket/thread 实现，支持匿名 CONNECT、SUBSCRIBE、PUBLISH QoS0/1 含 PUBACK、
  收 PUBLISH 回执、PINGREQ、断线重连与 `on_*` 回调；不实现 TLS/认证扩展，够 panel 用）。
- 新增 `sim/scripts/sim_panel.py`：把 `sim/vendor` 放进 `sys.path`，补默认参数
  `--broker 127.0.0.1 --broker-port 1883 --device cerberus_01 --prefix cerberus
  --probe http://127.0.0.1:8095 --port 8080`，再 `runpy.run_path('TOOLS/web/panel.py')`；
  `TOOLS/web/panel.py` 本身不改。默认只监听 `127.0.0.1`。
- 端口：板端 UI 用 8080（默认，与实车习惯一致）；8765 保留给 `sim_console.py`。
- `run_demo.sh`：启动 launch + sim_panel + sim_console，自动打开 `http://127.0.0.1:8080/`，
  输出两个地址；trap 同时杀 `sim_panel` 进程；`cleanup_sim.sh` 增加 `sim_panel` 精确清理。
- 板端 UI 的 OTA/4G/配置写入/地图保存等在仿真不可用（探针只读、无 systemd/OTA 环境），
  在 README 记为已知局限；若某页面因缺数据导致整页异常，处理方式为仿真侧数据兜底或
  文档标不可用，必要时再向用户确认能否改 `TOOLS/`。

## 测试与验收

1. `test_apartment_world.py`（新，标准库解析 XML + AABB 净空检查）：世界/分区/家具
   存在、门洞 ≥1.0m、出生点与 +x 净空、person 点净空、nav 目标点在自由空间。
2. `test_paho_shim.py`（新）：对 mini broker 测 CONNECT/SUBSCRIBE/PUBLISH QoS1/
   PING/重连；与 panel.py 联调 `/api/state` connected=true 且 telemetry 更新。
3. `test_sim_panel.py`（新，headless launch）：板端 UI 登录页/静态资源/`/api/state`、
   `/probe/map/meta`、`/cam` 200；经 `/api/teleop` 车真的动、`/api/command` 切模式与
   急停生效、telemetry 反映模式；回归列表加入该用例（`full_regression.py`）。
4. 更新 `sim/scripts/sim_nav_test.py` GOALS 为新公寓内 3 个自由点（客厅、穿过门洞到
   厨房、卧室门口/客厅西侧），保证 3/3 PASS。
5. 逐项核对并全量跑 `full_regression.py --skip-nav` 与 `sim_nav_test.py`；检查现有
   测试是否依赖旧空场地（follow/task smoke/chassis 直线路径），必要时微调家具位置。
6. 实测 `bash sim/scripts/run_demo.sh`：GUI 开启，8080 板端 UI 主要流程（视频、遥控、
   模式、急停、导航目标、地图）可用，8765 仍可用；`Ctrl+C` 或 `cleanup_sim.sh` 后
   无残留进程/端口；`git add` 只加本次任务文件并提交，README 更新场景/UI/局限。

## 审查后明确的口径（实现按此验收）

1. **地图/导航**：只要求实时 SLAM 地图显示 + 在板端 UI 点选/输入坐标下发导航目标
   （`nav.goto_indoor` 类命令，经 `remote_bridge` → Nav2）并真的到点；不预置公寓
   地图、不要求 POI 列表。地图保存/POI 增删/建图启停等写操作在仿真中不可用
   （探针 `--read-only` 返回 403），记入 README 局限，不做可写存储。
2. **不改 `TOOLS/`**：不破例修改 `TOOLS/web`；页面因仿真缺数据而不完整时，优先
   sim 侧数据兜底，兜底不了就记录为“仿真不可用”并从验收剔除。OTA/升级入口不
   额外做服务端硬拦（不改 TOOLS），README 明确警告仿真中勿点 OTA；配置写入本身
   会被只读探针拒绝。
3. **无登录页**：板端 UI 没有登录页，只有可选 HTTP Basic Auth；仿真默认关闭鉴权，
   与实车本机用法一致。测试验证首页/静态资源/接口，不测登录。
4. **健康/状态页**：板端专属项（4G/模组/systemd 服务等）在仿真显示缺失/异常可
   接受；达标口径是页面不崩、核心遥测/模式/急停/位姿/视频/地图正常。
5. **README 范围**：只更新 `sim/README.md`（及 `docs/`），不改根目录 `README.md`。

## 已知取舍留给实现

- 生成器产出 `.world` 的具体 SDF 组织（每件家具一个 static model + 命名清晰）。
- 点光源数量/强度以 GUI 可接受帧率为准。
- paho 兼容层内部线程/重连细节，只要通过上述测试且不阻塞 panel 主线程。
- sim_panel 测试放进统一回归会增加时长，可按实际耗时决定是否用单独用例名并在
  README 说明。
