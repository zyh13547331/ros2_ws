# 仿真公寓场景 + 板端 Web UI 复用 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把仿真场景换成 10m×7m 一室一厅一厨一卫公寓，并在不改 `TOOLS/`、`src/` 的前提下让板端 Web UI（`panel.py` + `TOOLS/web/ui`）直接跑在仿真上（8080），保留 8765 新手台。

**Architecture:** 场景由生成脚本产出单个 `.world`（静态几何 + 少量灯光），三个 launch 默认切新 world；板端 UI 由 `sim/vendor` 的最小 paho 兼容层 + `sim/scripts/sim_panel.py` 包装原样启动；`run_demo.sh` 同时起板端 UI 与新手台。全部改动限 `sim/`、`docs/`。

**Tech Stack:** Gazebo Classic 11 / SDF、ROS 2 Humble Python、标准库 socket/thread（paho 兼容层）、`http.server`（panel.py 原样）、mini_mqtt_broker。

**Spec:** `docs/superpowers/specs/2026-12-28-sim-apartment-and-board-ui-design.md`

## Global Constraints

- 不改 `src/`、`TOOLS/web/panel.py`、`TOOLS/web/ui/*`；只改 `sim/`、`docs/`。
- 不装 root/apt 依赖；用 `/usr/bin/python3`，不 source `.venv`；`ROS_DOMAIN_ID=0`。
- 命令前缀：`bash -lc 'source /opt/ros/humble/setup.bash; source build/native/install/setup.bash; source build/sim/install/setup.bash; export ROS_DOMAIN_ID=0; ...'`。
- 构建：`colcon build --base-paths sim sim/vision_ext --build-base build/sim --install-base build/sim/install --merge-install`。
- 每个测试前后 `bash sim/scripts/cleanup_sim.sh`；测试脚本沿用现有风格（`check()` 打印 `PASS/FAIL`，失败非零退出）。
- 提交只 `git add` 显式列出的本次文件（勿带 `.gitignore`、第一阶段未跟踪文件）。
- 机器人尺寸/footprint 不变：半长 0.20、半宽 0.192，inflation 0.34/0.38，雷达高 0.22m；门洞 ≥1.0m。
- 板端 UI 端口 8080 只监听 `127.0.0.1`；8765 保留。

## Review Focus

1. 新家具/墙挡住既有测试直线路径（出生点→+x ≥1.6m、person 默认点 (1.5,0)、客厅/厨房/卧室门洞）——由 Task 3 净空测试 + Task 6 全量回归兜住。
2. paho 兼容层分片/粘包、QoS1 回执、断线重连与后台线程阻塞 panel 请求——由 Task 1 对端测试兜住。
3. panel 在探针/视频暂时不可用时代理返回 502 但进程不崩、首页仍可开——由 Task 2 用例 + 代理路径断言兜住。
4. 板端 UI 急停锁存后 teleop/nav 被拒绝、nav 命令字段错误——由 Task 2 按 UI 真实协议（`safety.estop`/`safety.clear_estop`、`teleop.*`、`nav.goto_indoor {x,y,frame_id:'map'}`）测试兜住。
5. `run_demo.sh`/`cleanup_sim.sh` 漏杀 `sim_panel` 或误杀别的进程导致 8080 占用——由 Task 2 清理断言 + Task 6 手工验证兜住。

---

### Task 1: paho-mqtt 最小兼容层

**Files:**
- Create: `sim/vendor/paho/__init__.py`, `sim/vendor/paho/mqtt/__init__.py`, `sim/vendor/paho/mqtt/client.py`
- Test: `sim/scripts/test_paho_shim.py`

**Interfaces:**
- Consumes: `sim/cerberus_sim/scripts/mini_mqtt_broker.py`（`main`/`mqtt_publish` 可 import，测试起 broker 子进程）。
- Produces: `paho.mqtt.client`：`CallbackAPIVersion.VERSION2`；`Client(*args, client_id='', clean_session=True)`（兼容 panel 的 `mqtt.Client(api.VERSION2, client_id=..., clean_session=True)` 与 `Client(client_id=...)`，首个位置参数若是 CallbackAPIVersion 则忽略）；属性/方法 `on_connect`/`on_disconnect`/`on_message`、`username_pw_set(user, pw)`、`reconnect_delay_set(min_delay, max_delay)`、`connect_async(host, port, keepalive=60)`、`loop_start()`、`loop_stop()`、`subscribe(topic, qos=0)`、`publish(topic, payload, qos=0)` 返回对象含 `.rc`（0 成功）；`connect_async` 后后台线程连接/重连并循环读包；`on_connect(client, userdata, flags, reason_code, properties)` 的 `reason_code` 用 `int`（0 成功）；`on_message(client, userdata, msg)` 的 `msg` 有 `.topic: str`、`.payload: bytes`。

- [ ] **Step 1: 写失败测试 `sim/scripts/test_paho_shim.py`**
  - 起 `mini_mqtt_broker --host 127.0.0.1 --port <free>` 子进程+临时 log。
  - `sys.path.insert(0, sim/vendor)`；`Client` 连上后 `on_connect` 被调且 rc==0（5s 超时）。
  - `subscribe('t/#', qos=1)` 后用 broker 的 `mqtt_publish` 发 `b'{"v":1}'`，断言回调收到 topic/payload。
  - `publish('t/up', json, qos=1)` 返回 `.rc == 0`，等待 broker log jsonl 出现该 topic 且 payload 一致。
  - 断言 `on_disconnect` 在 broker 被杀后触发且 `loop_start` 线程为 daemon；测试结束杀 broker。
- [ ] **Step 2: 运行 `test_paho_shim.py` 确认 FAIL（ModuleNotFoundError）**
- [ ] **Step 3: 实现兼容层**
  - `sim/vendor/paho/mqtt/client.py` 用标准库 socket/thread；实现 MQTT 3.1.1 编码：CONNECT(clean, keepalive, 无认证除非设置了)、SUBSCRIBE/SUBACK、PUBLISH QoS0/1（带 packet id，收 PUBACK；收到的 QoS1 PUBLISH 回 PUBACK）、PINGREQ(keepalive/2 空闲时发)、DISCONNECT；`_read_packet` 处理 TCP 分片与 remaining length 多字节。
  - `publish` 在已连接时同步写 socket（加锁），未连接返回 `rc=1`；`connect_async` 只存参数，`loop_start` 起 daemon 线程做重连循环（退避用 `reconnect_delay_set` 值），收到 SUBSCRIBE 后由 `loop_start` 发；回调在后台线程调用。
- [ ] **Step 4: 运行 `test_paho_shim.py`，全 PASS**
- [ ] **Step 5: Commit**：`git add -- sim/vendor/paho/__init__.py sim/vendor/paho/mqtt/__init__.py sim/vendor/paho/mqtt/client.py sim/scripts/test_paho_shim.py && git commit -m "sim: add minimal paho mqtt compatibility layer for board panel" -- <同文件列表>`

---

### Task 2: 板端 UI 启动包装 + 联调用例 + run_demo/cleanup 接线

**Files:**
- Create: `sim/scripts/sim_panel.py`
- Create: `sim/scripts/test_sim_panel.py`
- Modify: `sim/scripts/run_demo.sh`（启动 sim_panel、自动开 8080、trap 杀 panel、输出两地址）
- Modify: `sim/scripts/cleanup_sim.sh`（`kill_matching` 名单加 `sim_panel`）
- Modify: `sim/scripts/full_regression.py`（`TESTS` 在 `test_remote_mqtt.py` 后加 `test_paho_shim.py`、`test_sim_panel.py`；后续 Task 3/5 各自再加 `test_apartment_world.py`、`test_robot_appearance.py`）

**Interfaces:**
- Consumes: Task 1 兼容层；`TOOLS/web/panel.py` 原 CLI；`full.launch.py` 参数 `use_slam/nav/task/vision/voice_sim/cloud/mock_cloud/video/monitor/mqtt_broker/probe/chassis_driver/gui`。
- Produces: `sim_panel.py` 默认参数 `--broker 127.0.0.1 --broker-port 1883 --device cerberus_01 --prefix cerberus --probe http://127.0.0.1:8095 --port 8080`，用户额外参数追加在后覆盖；`run_demo.sh` 同时起 8080+8765，自动打开 `http://127.0.0.1:8080/`。

- [ ] **Step 1: 实现 `sim/scripts/sim_panel.py`**
  - `REPO=dirname×3`；`sys.path.insert(0, sim/vendor)`；`panel = REPO/TOOLS/web/panel.py`；`sys.argv = [panel] + DEFAULTS + sys.argv[1:]`；`runpy.run_path(panel, run_name='__main__')`。不改 panel.py。
- [ ] **Step 2: 写失败测试 `sim/scripts/test_sim_panel.py`（headless）**
  - 启动 `full.launch.py gui:=false use_task:=true task_mode:=idle follow_force_nav2:=false use_vision:=false use_person:=false use_voice_sim:=false use_cloud:=false use_mock_cloud:=false use_video:=true use_probe:=true use_chassis_driver:=true`（其余默认：slam/nav/monitor/broker 开）；`SIM_PANEL_PORT` 用空闲端口启动 `sim_panel.py --port <port>`（默认 broker 等）。
  - 等待 `/api/state` 返回 `connected==true` 且 `telemetry` 非空（≤60s）；同时等 Nav2 全部 lifecycle active（沿用 `sim_nav_test.py` 里的判定方式，≤120s）。
  - 断言：`GET /` 200 且含 `Cerberus 控制台`；`/m` 200；`/ui/assets/core.js` 200；`/probe/map/meta` 200 且 `has_map is True`；`/cam` 200 且 content-type 为 `multipart/x-mixed-replace`；`/api/state` 的 `pose.pose` 有 x/y。
  - 板端 UI 协议联调（用 urllib 打 panel HTTP，不走浏览器）：
    1. `POST /api/command {"command_type":"mode.set","payload":{"mode":"teleop"}}` → `ok` 且 msg_id 在 `/api/state` 的 acks 中 ok、telemetry mode 变 teleop；
    2. `POST /api/teleop {"vx":0.15,"wz":0,"ensure":true}` 连续 1.5s 后 `{"vx":0,"wz":0,"ensure":true}` + `POST /api/command teleop.disable`，读 `/probe/pose` 位移 >0.05m；
    3. `POST /api/command safety.estop {}` → 等 telemetry `estop` 为真，再发 teleop 位移 <0.03m；`safety.clear_estop {}` 后恢复；
    4. `POST /api/command nav.goto_indoor {"x":-1.6,"y":-0.4,"frame_id":"map"}` → ack ok 且 ≤60s 内 `/probe/pose` 到点（容差 0.35m）或 telemetry `active_goal` 消失且位姿在目标附近；再 `nav.cancel`。
  - 探针/视频不可用降级：停掉视频/探针（或在测试末尾模拟请求不存在端口？——采用：先停 sim_panel 再以 `--probe http://127.0.0.1:1 --port <port2>` 重启，断言 `/` 200、`/probe/map/meta` 非 200 且进程仍存活）。
  - 失败时打印 launch/panel 日志尾部；退出前杀 panel + launch，调用 `cleanup_sim.sh`。全部 `check()` 通过返回 0。
- [ ] **Step 3: 运行 `test_sim_panel.py` 确认 FAIL（sim_panel.py 尚未就绪/断言失败）**
- [ ] **Step 4: 改 `run_demo.sh`、`cleanup_sim.sh`、`full_regression.py`**
  - run_demo：`PANEL_PID` 起 `/usr/bin/python3 "$SIM/scripts/sim_panel.py"` 日志 `sim/logs/sim_panel.log`；cleanup trap 杀 `PANEL_PID`；等待 `http://127.0.0.1:8080/` 可访问后自动打开该地址；banner 写 8080 板端 UI、8765 新手台（语音/自动演示）。
  - cleanup_sim.sh：进程名匹配名单加 `sim_panel`（与现有列表同格式，只匹配该名字）。
- [ ] **Step 5: 跑 `test_sim_panel.py` 全 PASS；`full_regression.py --only test_mini_mqtt_broker,test_remote_mqtt,test_sim_panel --skip-nav` PASS**
- [ ] **Step 6: Commit**（显式 add 上述 5 个文件）

---

### Task 3: 公寓场景生成脚本 + world + launch/setup 默认切换 + 净空测试

**Files:**
- Create: `sim/scripts/gen_apartment_world.py`（纯标准库，运行后写 `sim/world/cerberus_sim_apartment.world`）
- Create: `sim/world/cerberus_sim_apartment.world`（生成物，提交）
- Create: `sim/scripts/test_apartment_world.py`
- Modify: `sim/setup.py`（world 安装加 `world/cerberus_sim_apartment.world`）
- Modify: `sim/launch/full.launch.py`、`sim/launch/robot.launch.py`、`sim/launch/sim.launch.py`（默认 world 改为公寓；保留 `world` 参数可切回 `cerberus_sim_room.world`）
- Modify: `sim/scripts/full_regression.py`（`TESTS` 加 `test_apartment_world.py`）

**Interfaces:**
- Consumes: 旧 world 的 WorldPlugin（`gazebo_ros_state`）等头部结构，直接沿用 `sim/world/cerberus_sim_room.world` 的 `<world>` 头与 physics。
- Produces: `cerberus_sim_apartment.world` 内 static model 命名：`wall_north/south/east/west`、`wall_living_kitchen_s/n`、`wall_south_north_w/m/e`、`wall_bed_bath`，地板 `floor_living/kitchen/bedroom/bath`（visual-only 无 collision），家具命名见布局表；`gen_apartment_world.py` 底部提供 `build_world() -> str` 与 `if __name__=='__main__'` 写文件。

**布局表（坐标/尺寸单位 m，盒体中心 x y z + 尺寸 sx sy sz；圆柱 r h）：**
- 外墙高 2.2（z=1.1），厚 0.12：north/south center (0, ±3.5)，size (10.24, 0.12, 2.2)；west/east center (±5, 0)，size (0.12, 7.12, 2.2)。
- 内墙厚 0.12 高 2.2：
  - `wall_living_kitchen_s`：x=0.9，y∈[-3.5,-0.6] → center (0.9,-2.05)，size (0.12, 2.9, 2.2)；
  - `wall_living_kitchen_n`：x=0.9，y∈[0.6,1.3] → center (0.9,0.95)，size (0.12,0.7,2.2)；
  - `wall_south_north_w`：y=1.3，x∈[-5,-2.5] → center (-3.75,1.3)，size (2.5,0.12,2.2)；
  - `wall_south_north_m`：y=1.3，x∈[-1.5,2.3] → center (0.4,1.3)，size (3.8,0.12,2.2)；
  - `wall_south_north_e`：y=1.3，x∈[3.3,5] → center (4.15,1.3)，size (1.7,0.12,2.2)；
  - `wall_bed_bath`：x=0.5，y∈[1.3,3.5] → center (0.5,2.4)，size (0.12,2.2,2.2)。
- 地板（visual-only，z=0.003，厚 0.006）：客厅 [-5,0.9]×[-3.5,1.3]（木色 0.55 0.38 0.24）、厨房 [0.9,5]×[-3.5,1.3]（浅灰 0.78 0.79 0.80）、卧室 [-5,0.5]×[1.3,3.5]（木色）、卫生间 [0.5,5]×[1.3,3.5]（浅蓝灰 0.75 0.82 0.85）。
- 客厅家具：
  - `sofa`：底座(-4.45,-1.2,0.2) size(0.85,2.0,0.40) 棕灰；靠背(-4.83,-1.2,0.6) size(0.18,2.0,0.55)；扶手两块(-4.45,-2.11,0.45)/( -4.45,-0.29,0.45) size(0.85,0.18,0.5)；
  - `coffee_table`：(-3.1,-1.2,0.22) size(0.7,1.0,0.44) 木色；
  - `rug_living`：visual-only (-3.0,-1.2,0.008) size(2.0,2.6,0.008) 暗红；
  - `tv_cabinet`：(-1.2,-3.2,0.25) size(1.6,0.4,0.5)；`tv`：(-1.2,-3.45,0.95) size(1.2,0.06,0.7) 黑；
  - `bookshelf`：(-4.7,0.6,0.6) size(0.5,0.9,1.2)；
  - `floor_lamp`：圆柱 (-4.5,-3.1)，杆 r=0.03 h=1.5，灯罩 r=0.18 h=0.25（中心 z=1.55）；
  - `plant`：圆柱盆栽 (0.55,1.0)，盆 r=0.14 h=0.3、叶 r=0.20 h=0.7；
- 厨房/餐厅：
  - `kitchen_counter`：base (4.64,-2.0,0.45) size(0.6,2.8,0.9)；台面 (4.64,-2.0,0.92) size(0.62,2.84,0.04)；水槽 (4.64,-2.0,0.945) size(0.35,0.5,0.03) 深灰；灶台 (4.64,-3.0,0.945) size(0.4,0.55,0.03) 黑；吊柜 (4.82,-2.0,1.55) size(0.22,2.8,0.55)；
  - `fridge`：(4.62,-0.05,0.9) size(0.62,0.8,1.8) 浅银；
  - `dining_table`：桌面 (2.7,-1.3,0.74) size(1.2,0.8,0.05)，桌腿 (2.7,-1.3,0.36) size(0.15,0.15,0.72)；
  - `chair_n1` (2.35,-0.45,0.24) size(0.4,0.4,0.48)+靠背 (2.35,-0.66,0.7) size(0.4,0.04,0.5)；`chair_n2` (3.05,-0.45,…) 同；`chair_s1` (2.35,-2.15,…)+靠背 y=-1.94；`chair_s2` (3.05,-2.15,…)；
- 卧室：
  - `bed`：床架 (-4.0,2.45,0.25) size(2.0,1.5,0.5)；床垫 (-4.0,2.45,0.6) size(1.9,1.4,0.2)；枕头两个 (-4.72,2.1,0.78)/(-4.72,2.8,0.78) size(0.3,0.45,0.12)；
  - `nightstand`：(-2.9,3.22,0.25) size(0.4,0.38,0.5)；台灯圆柱 (-2.9,3.22) r=0.08 h=0.25 z=0.75；
  - `wardrobe`：(-0.55,3.2,0.9) size(1.7,0.45,1.8)；
  - `rug_bedroom`：visual-only (-2.0,2.3,0.008) size(1.6,1.4,0.008)；
- 卫生间：
  - `toilet_tank`：(0.65,2.0,0.5) size(0.2,0.45,0.7)；`toilet_bowl`：圆柱 (1.05,2.0) r=0.22 h=0.4；
  - `vanity`：(1.8,3.15,0.45) size(1.1,0.5,0.9)；`mirror`：(1.8,3.43,1.5) size(0.9,0.03,0.8) 浅蓝 visual+collision 均可；
  - `shower_tray`：(4.3,2.55,0.06) size(1.3,1.6,0.12)；`shower_glass_w`：(3.68,2.55,1.0) size(0.04,1.6,1.9)；`shower_glass_s`：(4.3,1.78,1.0) size(1.3,0.04,1.9)；
  - `washer`：(0.95,3.0,0.45) size(0.6,0.55,0.9)；
- 灯光：world 加 2 个 `point` light（客厅 (-2,-1,2.0)、厨房 (2.8,-1.2,2.0)，diffuse 1 0.95 0.85，attenuation 0 8 0.5，cast_shadows false），world ambient 0.55。

- [ ] **Step 1: 写失败测试 `sim/scripts/test_apartment_world.py`**
  - 解析 `sim/world/cerberus_sim_apartment.world` XML：所有 link 的 collision box/cylinder（含模型 pose 偏移，忽略 visual-only 与 ground_plane/sun/灯光）生成 2D AABB 列表。
  - 断言模型名存在：墙 6 段、地板 4、`sofa` `coffee_table` `tv_cabinet` `bookshelf` `floor_lamp` `plant` `kitchen_counter` `fridge` `dining_table` `chair_n1` `bed` `wardrobe` `toilet_bowl` `vanity` `shower_tray` `washer`；`wall_*` 高度=2.2。
  - 净空断言（点/线段到 AABB 距离）：原点半径 0.70 内无碰撞；走廊 x∈[0.12,1.60], y∈[-0.30,0.30] 无碰撞；person 点 (1.5,0) 半径 0.35 无碰撞；各门洞中心线通道：x=0.9,y=-0.5..0.5；y=1.3,x=-2.4..-1.6；y=1.3,x=2.4..3.2 宽 0.2 通道无碰撞。
  - 断言墙体确实存在（门洞两侧非空）：点 (0.9,1.0)、(1.3,1.3)、(3.9,1.3) 落在墙 AABB 内。
  - 断言 3 个导航目标点周围 0.45 无碰撞且互相连通（沿折线粗检 0.1m 步长不碰：`(0,0)->(2.2,0.3)`, `(2.2,0.3)->(0,0)->(-1.6,-0.4)`, `(-1.6,-0.4)->(-2.0,1.3)->(-2.0,2.3)` 且与门洞一致）。
  - 断言 `build_world()` 输出与磁盘文件一致（防手改不同步）。
  - 断言三个 launch 默认 world 指向 `cerberus_sim_apartment.world`（grep 文本）。
- [ ] **Step 2: 运行 `test_apartment_world.py` 确认 FAIL（文件不存在）**
- [ ] **Step 3: 实现 `gen_apartment_world.py` 并运行生成 `.world`；改 `setup.py` + 3 个 launch**
  - 模型用 `<static>true</static>`；墙/家具 link 带 collision+visual（颜色用 `<material><ambient/><diffuse/>`；木色等按布局表）；`floor_*`/`rug_*` 只 visual 无 collision；复用原 world 的 `<world name="default">` 头（含 `gazebo_ros_state` WorldPlugin、physics、include sun/ground_plane）并追加灯光。
  - `colcon build ...`（带两个 base path）。
- [ ] **Step 4: 运行 `test_apartment_world.py` 全 PASS；`test_robot_launch_args.py` PASS（确认默认 world 可启动）**
- [ ] **Step 5: Commit**（显式 add：生成脚本、world、测试、setup.py、3 个 launch）

---

### Task 4: 新场景导航目标点 + 实测

**Files:**
- Modify: `sim/scripts/sim_nav_test.py`（`GOALS` 与注释）

**Interfaces:**
- Consumes: Task 3 的世界与净空；`sim_nav_test.py` 现有 `GOALS=[(x,y,yaw),...]`、`POS_TOL=0.30`、`YAW_TOL=0.40`、`GOAL_TIMEOUT=90`。
- Produces: `GOALS = [(2.2, 0.3, 0.0), (-1.6, -0.4, 0.0), (-2.0, 2.3, 0.0)]`（穿 1.2m 客厅→厨房门洞、回客厅、穿 1.0m 卧室门洞）。

- [ ] **Step 1: 改 `GOALS` 与注释（删掉“两根柱子”旧描述，写公寓三点）**
- [ ] **Step 2: 构建后跑 `cleanup_sim.sh` + `ROS_DOMAIN_ID=0 /usr/bin/python3 sim/scripts/sim_nav_test.py`，3/3 PASS（结果在 `sim/logs/nav_test_result.json`）**
  - 若某点因家具/门洞失败：只调家具位置（保持净空测试通过）或微调目标点，不放宽容差；仍失败则记录并回报。
- [ ] **Step 3: `test_apartment_world.py` 目标点折线断言按最终 GOALS 同步，PASS**
- [ ] **Step 4: Commit**（显式 add：sim_nav_test.py、test_apartment_world.py 若改）

---

### Task 5: 车外观纯视觉装饰（sim-only）

**Files:**
- Create: `sim/urdf/cerberus_sim_appearance.xacro`
- Modify: `sim/urdf/cerberus_sim.xacro`（include appearance）
- Modify: `sim/setup.py`（urdf 列表加 appearance）
- Create: `sim/scripts/test_robot_appearance.py`；Modify: `sim/scripts/full_regression.py`（`TESTS` 加 `test_robot_appearance.py`）

**Interfaces:**
- Consumes: 原 URDF 的 `base_link`、`lidar_link`（名称以实际 `cerberus.urdf.xacro` 为准；先用 `xacro` 展开确认）。
- Produces: 若干 `appearance_*` link，全部 `fixed` 关节挂在 `base_link`（或对应传感器 link），只含 `<visual>`、无 `<collision>`、不改任何原 link。

- [ ] **Step 1: 写失败测试 `sim/scripts/test_robot_appearance.py`（检查 appearance xacro 被主 xacro include、每个 appearance link 无 collision、fixed 关节连到原 link、`xacro` 展开后的 URDF 含装饰 link 且碰撞 link 数量与原 URDF 相同）**
- [ ] **Step 2: 运行确认 FAIL**
- [ ] **Step 3: 实现外观（同布局表思路的克制装饰）**
  - 侧裙两块：±y 0.105 附近薄色块（蓝/青），不超出原宽/长；前保险杠薄条 x≈0.205；顶盖装饰条；雷达底座罩（不挡雷达）；摄像头环；状态灯条（Gazebo/Green 等材质）。全部纯 visual；位置不与轮子/履带穿插明显。
- [ ] **Step 4: 构建；跑新测试 + `test_robot_launch_args.py` + `test_chassis_closed_loop.py` PASS（确认物理/传感器未受影响）**
- [ ] **Step 5: Commit**（显式 add：appearance xacro、xacro 主文件、setup.py、测试文件、full_regression.py 如加）

---

### Task 6: run_demo/README 收尾 + 全量验证

**Files:**
- Modify: `sim/README.md`（场景说明与布局、板端 UI 8080 用法/局限、新增测试与实测结果、已知坑如需要）
- 如需：`sim/scripts/run_demo.sh`/`cleanup_sim.sh` 修正

- [ ] **Step 1: 实测 `bash sim/scripts/run_demo.sh`（GUI）**
  - 打开 `http://127.0.0.1:8080/` 与 `/m`：首页、视频、地图、状态、模式/急停、遥控（车在 Gazebo 动）、导航目标（至少下发到客厅点并到点）；`http://127.0.0.1:8765/` 仍可用（语音回“收到”）；
  - 确认 `cleanup_sim.sh` 后 8080/8765/8090/8095/1883/8300 均释放、无 `sim_panel`/`sim_console`/`gzserver` 残留（run_demo 用后台 shell 起，验证后 kill 并等 trap 清理）。
- [ ] **Step 2: 跑 `full_regression.py --skip-nav`（含新增 `test_paho_shim`/`test_apartment_world`/`test_sim_panel` 等，全部 PASS）与 `sim_nav_test.py` PASS**
  - 记录实际结果到 `sim/README.md`；`test_robot_appearance.py` 也加入 `TESTS`。
- [ ] **Step 3: 更新 `sim/README.md`**：新场景/目录、8080 板端 UI 命令与局限（OTA/4G/配置写入/POI/地图保存/建图启停不可用）、生成脚本用法、测试清单/结果、旧 world 保留方式、已知坑补充（paho 兼容层、端口代理绕过等）。
- [ ] **Step 4: 提交**：`git add -- sim/README.md [需修改的 sim 脚本] && git commit -m "sim: apartment world, board web UI reuse, docs and verification" -- <文件列表>`
- [ ] **Step 5: 清理**：确保 `git status` 不含本次遗漏或误加用户文件。
