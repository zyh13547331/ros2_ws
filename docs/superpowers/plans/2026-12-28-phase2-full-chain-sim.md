# 第二阶段全链路仿真 + 固件近似模型 实现计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在 `cerberus/sim/` 用 Gazebo Classic 11 拉起接口级全链路（视觉/跟随/任务/语音/云端/MQTT/探针/视频/真实底盘驱动 + pty 虚拟固件），并支持 ideal / physical 两档固件行为近似。

**Architecture:** `sim/launch/full.launch.py` 为总入口；仅对 x86 缺失硬件提供 Python 替身（相机桥、检测器、目标驱动、语音文本注入、mock 云端、mini MQTT broker、虚拟固件），其余全部运行 `build/native/install` 的真实二进制；底盘用 pty 虚拟 MCU 对接真实 `chassis_driver`，经 `cmd_vel_sim` 与 Gazebo 闭环。

**Tech Stack:** ROS 2 Humble / rclpy / rclcpp、Gazebo Classic 11 (`gazebo_ros`, `gazebo_plugins`)、Python 3.10、numpy、OpenCV、ament_python + 独立 ament_cmake（仅编译真实 vision 扩展节点）、`x5_protocol.py`。

**Spec:** `cerberus/docs/superpowers/specs/2026-12-28-phase2-full-chain-sim-design.md`

## Global Constraints

- 不修改 `src/` 下任何文件；所有改动只允许在 `sim/`、`docs/`。
- 不改实机参数/launch；仿真固件参数只做对照实验，不得用于实车调参。
- 必须保留第一阶段用例通过：`sim/scripts/sim_smoke.py`、`sim/scripts/sim_nav_test.py`。
- 命令一律 `bash -lc 'cd /home/yuhao9/cerberus && source /opt/ros/humble/setup.bash && source build/native/install/setup.bash && source build/sim/install/setup.bash && ROS_DOMAIN_ID=0 ...'`；用 `/usr/bin/python3`，不 source `.venv`。
- 构建：`colcon build --base-paths sim --build-base build/sim --install-base build/sim/install --merge-install`。
- 不依赖需要 root/apt 的组件（mosquitto、paho、ffmpeg、aplay、edge-tts、supervision 均不可假定存在）；TTS 用 `tts_engine:=none`。
- 每个集成测试启动前/结束（`finally`）都调用 `bash sim/scripts/cleanup_sim.sh`；仿真脚本默认无头、串行执行。
- 所有新增可执行文件用 `console_scripts` 注册到 `cerberus_sim`，节点名统一 `sim_*` / `mock_*` / `mini_*`；新增启动参数默认保持第一阶段行为，`full.launch.py` 才启用全链路。
- 地图基线：`full.launch.py` 默认在线 SLAM，不加载实车地图；`use_slam:=false` 时必须能在无地图下测试纯底盘/检测/语音链路。
- `chassis_driver` 的 `cmd_vel` 在 full 模式 remap 到 `cmd_vel_mux`；Gazebo `diff_drive` 的输入话题通过 xacro 参数区分（`cmd_vel`、`cmd_vel_mux`、`cmd_vel_sim`），禁止任何 topic 回环。

## Review Focus

- 深度图转换：`/camera/depth/image_raw` 从 Gazebo `32FC1` 米转 `16UC1` 毫米时 NaN/Inf/越界必须写 0，不能溢出回绕；由 Task 2 测试。
- 相机光学坐标系：所有相机话题 frame 必须是 `camera_optical_frame`，且 `camera_link -> camera_optical_frame` TF 旋转正确，否则 `semantic_projection_node` 点云整体错位；由 Task 2/6 测试。
- MQTT 分片与 QoS1：mini broker 必须能处理逐字节分片到达的 CONNECT 和 QoS1 的 PUBACK/转发；由 Task 10 测试。
- pty 断开恢复：虚拟固件在从端关闭/重开后必须继续存活并恢复上行帧，不能抛未捕获异常退出；由 Task 13 测试。
- 语音唤醒顺序：`consult` 文本必须在 `awake` 窗口打开后下发，否则 `cloud_gateway` 直接忽略；由 Task 8 测试。

---

### Task 1: 仿真启动参数化与清理扩展

**Files:**
- Modify: `sim/urdf/cerberus_sim.xacro`, `sim/urdf/cerberus_sim_plugins.xacro`, `sim/launch/robot.launch.py`, `sim/scripts/cleanup_sim.sh`
- Test: `sim/scripts/test_robot_launch_args.py`（Create）

**Interfaces:**
- Consumes: 现有 `sim/scripts/cleanup_sim.sh`、`sim/launch/robot.launch.py`
- Produces: xacro 参数 `odom_topic`（默认 `/odom`）、`cmd_vel_topic`（默认 `cmd_vel`）、`enable_imu`（默认 `true`）；`robot.launch.py` 同名 launch 参数（另有 `use_odom_tf` 默认 `true`）；gzserver 加载 `libgazebo_ros_state.so`，服务 `/get_entity_state`、`/set_entity_state` 可用；`cleanup_sim.sh` 清理所有新增真实/仿真节点及 `/tmp/cerberus_chassis_pty`

- [ ] **Step 1: 写失败测试 `sim/scripts/test_robot_launch_args.py`**

沿用 `sim_smoke.py` 结构（启动子进程、`cleanup_sim.sh` 前置/`finally`、rclpy 节点），启动：
`ros2 launch cerberus_sim robot.launch.py odom_topic:=/ground_truth/odom use_odom_tf:=false cmd_vel_topic:=cmd_vel_sim enable_imu:=false`
断言（带超时，失败打印 FAIL 并 `sys.exit(1)`）：
  - 5s 内收到 `/ground_truth/odom`；`/odom` 在 3s 内 0 帧；`/imu` 在 3s 内 0 帧；`/tf` 中不存在 `odom->base_footprint`；
  - 向 `/cmd_vel` 发 0.2 m/s 持续 1.0s 后 `/ground_truth/odom` 位移 < 0.05m（该话题未被 diff_drive 订阅）；
  - 向 `/cmd_vel_sim` 发 0.2 m/s 持续 1.5s 再发 0，位移 > 0.15m；
  - 服务 `/get_entity_state` 与 `/set_entity_state` 存在。
默认参数回归：再以无参数 `robot.launch.py` 断言 `/odom` 与 `/imu` 都有数据、`odom->base_footprint` TF 存在（同一脚本第二段）。

- [ ] **Step 2: 运行测试确认失败**

`ROS_DOMAIN_ID=0 /usr/bin/python3 sim/scripts/test_robot_launch_args.py` → 期望 FAIL（xacro/launch 不识别新参数、服务不存在）。

- [ ] **Step 3: 实现参数化**

- `sim/urdf/cerberus_sim.xacro`：顶部加 `<xacro:arg name="odom_topic" default="/odom"/>`、`cmd_vel_topic` 默认 `cmd_vel`、`enable_imu` 默认 `true`，在 include 插件前用 `<xacro:property>` 把 `$(arg ...)` 转成属性传入（插件文件里用 `${odom_topic}` 等）。
- `sim/urdf/cerberus_sim_plugins.xacro`：diff_drive 的 remap 改为 `cmd_vel:=${cmd_vel_topic}`；p3d 的 `<topic_name>${odom_topic}</topic_name>`；IMU `<gazebo reference="imu_link">` 整块用 `<xacro:if value="${enable_imu}">` 包住。
- `sim/launch/robot.launch.py`：新增 `DeclareLaunchArgument` 与 `Command(['xacro ', sim_xacro, ' odom_topic:=', odom_topic, ' cmd_vel_topic:=', cmd_vel_topic, ' enable_imu:=', enable_imu])`；`odom_tf` 节点加 `condition=IfCondition(use_odom_tf)`；gzserver 命令追加 `-s libgazebo_ros_state.so`。
- `sim/scripts/cleanup_sim.sh`：追加精确进程名清理 `ros_probe_cpp|monitor_node|remote_bridge|cloud_gateway_node|mjpeg_relay|chassis_driver|byte_tracker_node|semantic_projection_node|mode_manager|follow_person|slam_toolbox|mock_cloud_server|mini_mqtt_broker|sim_chassis_firmware`（放在独立脚本内避免自匹配），并 `rm -f /tmp/cerberus_chassis_pty`。

- [ ] **Step 4: 运行测试通过 + 第一阶段回归**

运行 `test_robot_launch_args.py` → PASS；再跑 `sim/scripts/sim_smoke.py` → PASS。

- [ ] **Step 5: 提交**

```bash
git add -- sim/urdf/cerberus_sim.xacro sim/urdf/cerberus_sim_plugins.xacro sim/launch/robot.launch.py sim/scripts/cleanup_sim.sh sim/scripts/test_robot_launch_args.py
git commit -m "sim: parameterize robot launch topics/xacro args and extend cleanup"
```

---

### Task 2: `sim_camera_bridge`（话题对齐 + 深度编码 + 光学 TF）

**Files:**
- Create: `sim/cerberus_sim/scripts/sim_camera_bridge.py`
- Modify: `sim/setup.py`（注册 `sim_camera_bridge`，安装 `config/`、`models/` 目录项后续任务追加）
- Test: `sim/scripts/test_camera_bridge.py`

**Interfaces:**
- Consumes: Gazebo 话题 `/camera/rgb/image_raw`（rgb8）、`/camera/rgb/camera_info`、`/camera/depth/image_raw`（32FC1 米）；TF `camera_link`
- Produces: 节点 `sim_camera_bridge`；发布 `/camera/color/image_raw`、`/camera/color/camera_info`、`/camera/depth/image_raw`（16UC1 毫米），三者 `header.frame_id="camera_optical_frame"` 且保留原 stamp；静态 TF `camera_link -> camera_optical_frame`，rpy `(-pi/2, 0, -pi/2)`；参数 `rgb_topic`、`rgb_info_topic`、`depth_in_topic`、`color_image_topic`、`color_info_topic`、`depth_out_topic`、`camera_frame`、`optical_frame`

- [ ] **Step 1: 写失败测试 `sim/scripts/test_camera_bridge.py`**

启动 `robot.launch.py` + `ros2 run cerberus_sim sim_camera_bridge`（记录日志到 `sim/logs/camera_bridge_test.log`）；断言：
  - 5s 内收到三类输出话题各 ≥5 帧；image `width=320 height=240 encoding=rgb8`，camera_info `k[0]>0` 且 `width=320`；
  - depth `encoding=="16UC1"`、`step==width*2`，帧中至少 10% 像素值在 `100..8000`（mm），不存在负值（uint16 防回绕）；
  - 三话题 frame 均为 `camera_optical_frame`；
  - TF `camera_link->camera_optical_frame` 存在；用旋转矩阵验证光学系 +z 方向在 `camera_link` 中为 `+x`（误差 <0.05）。
  - 单元断言（直接 import 节点模块的纯函数 `depth_to_mm16(arr: np.ndarray) -> np.ndarray`）：输入含 `nan/inf/-1/0.001/100` 时输出为 `[0,0,0,1,65535]`（`np.clip(round(v*1000),0,65535)`，非有限与非正→0）。

- [ ] **Step 2: 运行测试确认失败**

`ROS_DOMAIN_ID=0 /usr/bin/python3 sim/scripts/test_camera_bridge.py` → FAIL（节点不存在/话题缺失）。

- [ ] **Step 3: 实现 `sim_camera_bridge.py`**

rclpy 节点 `sim_camera_bridge`；订阅用 SensorDataQoS；`depth_to_mm16` 独立函数（numpy：`arr` 为 float32 2D，`out[~np.isfinite] = 0`，`out = np.clip(np.rint(arr*1000.0), 0, 65535).astype(np.uint16)`）；输出 image `encoding='16UC1'`, `is_bigendian=0`, `step=w*2`，保留 `header.stamp`，改写 `header.frame_id`；camera_info 复制并改写 frame；发布器 QoS `KeepLast(1)` best_effort；启动时用 `StaticTransformBroadcaster` 发一次 `camera_link->camera_optical_frame` 旋转（四元数由 rpy 计算）；`rgb8` 图不拷贝像素；`main()` 中 `rclpy.init` + `spin` + 异常退出清理。`setup.py` 的 `entry_points` 增加 `sim_camera_bridge = cerberus_sim.scripts.sim_camera_bridge:main`。

- [ ] **Step 4: 构建并跑测试通过**

`colcon build ... --merge-install`（日志 tail -30）；`test_camera_bridge.py` → PASS。

- [ ] **Step 5: 提交**

```bash
git add -- sim/cerberus_sim/scripts/sim_camera_bridge.py sim/setup.py sim/scripts/test_camera_bridge.py
git commit -m "sim: add camera bridge aligning topics, depth encoding and optical frame"
```

---

### Task 3: `full.launch.py` 编排骨架与任务模式切换

**Files:**
- Create: `sim/launch/full.launch.py`
- Modify: `sim/setup.py`（安装 `launch/full.launch.py`）
- Test: `sim/scripts/test_full_task_smoke.py`

**Interfaces:**
- Consumes: Task 1 的 `robot.launch.py` 参数；`cerberus_task_cpp/launch/task.launch.py`（`mode`、`follow_force_nav2`、`task_params`）；`cerberus_navigation/launch/navigation.launch.py`；`slam_toolbox` 启动方式同 `sim.launch.py`
- Produces: `full.launch.py` 最终参数表：`world`、`gui=false`、`z=0.02`、`use_sim_time=true`、`use_slam=true`、`use_nav=true`、`use_task=true`、`task_mode=idle`、`follow_force_nav2=false`、`use_vision=true`、`use_person=false`、`person_x=1.5`、`person_y=0.0`、`person_ghost=false`、`use_voice_sim=true`、`use_cloud=true`、`use_mock_cloud=true`、`use_video=true`、`use_monitor=true`、`use_mqtt_broker=true`、`use_probe=true`、`use_chassis_driver=true`、`firmware_model=ideal`、`driver_compensation=''`、`firmware_stall=''`。本任务先只实现 robot/task/slam/nav 部分与参数声明，其余参数声明默认 `false` 待后续任务逐个打开默认值

- [ ] **Step 1: 写失败测试 `sim/scripts/test_full_task_smoke.py`**

启动 `ros2 launch cerberus_sim full.launch.py use_slam:=false use_nav:=false use_vision:=false use_person:=false use_voice_sim:=false use_cloud:=false use_mock_cloud:=false use_video:=false use_monitor:=false use_mqtt_broker:=false use_probe:=false use_chassis_driver:=false`（日志 `sim/logs/full_task_smoke.log`）；断言：
  - `/cerberus/mode/state` 发布且初值含 `idle`；服务 `/cerberus/mode/set_mode`、`/cerberus/mode/get_mode` 存在；`/cerberus/task/status` 有发布者（`follow_person` 常驻）；
  - 调 `/cerberus/mode/set_mode` `mode='waypoint'` 成功，1s 内 `/cerberus/mode/state` 含 `waypoint`；
  - 以 10Hz 向 `/cmd_vel` 发布 `linear.x=0.15` 1.5s 后停止，`/odom` 起点到终点 x 位移 > 0.10m（mode_manager 透传到 `cmd_vel_mux`，Gazebo diff_drive 订阅 `cmd_vel_mux`）；
  - 切回 `idle` 后 0.5s 再发 `/cmd_vel` 0.15 1.0s，位移 < 0.03m；
  - 反向验证：另起一次 `use_task:=false use_nav:=false`，直接向 `/cmd_vel` 发 0.15 1.5s，位移 > 0.10m（此时 xacro `cmd_vel_topic` 走 `cmd_vel`）。

- [ ] **Step 2: 运行测试确认失败**

运行测试 → FAIL（full.launch.py 不存在）。

- [ ] **Step 3: 实现 `full.launch.py` 骨架**

- 用 `OpaqueFunction` 解析：`use_chassis_driver ? (odom_topic=/ground_truth/odom, use_odom_tf=false, enable_imu=false, cmd_vel_topic=cmd_vel_sim) : (use_task ? cmd_vel_topic=cmd_vel_mux : cmd_vel, use_odom_tf=true, enable_imu=true)`；
- include `robot.launch.py` 传上述参数；slam Timer 8s（`IfCondition(use_slam)`，参数同 `sim.launch.py`）；nav Timer 12s（`use_sim_time`）；task include `cerberus_task_cpp/launch/task.launch.py`（`mode:=task_mode`、`follow_force_nav2:=follow_force_nav2`，`IfCondition(use_task)`）。
- 后续任务在本文件按 `IfCondition` 增量追加节点（每任务只改自己那几行）。
- `setup.py` data_files 增加 `launch/full.launch.py`。

- [ ] **Step 4: 构建并跑测试通过**

- [ ] **Step 5: 提交**

```bash
git add -- sim/launch/full.launch.py sim/setup.py sim/scripts/test_full_task_smoke.py
git commit -m "sim: add full-chain launch skeleton with task mode manager"
```

---

### Task 4: `cerberus_sim_vision_ext` 编译真实 tracker / semantic_projection

**Files:**
- Create: `sim/vision_ext/CMakeLists.txt`, `sim/vision_ext/package.xml`
- Test: `sim/scripts/test_vision_ext.py`

**Interfaces:**
- Consumes: `src/cerberus_vision_cpp/src/{byte_tracker_main,byte_tracker_node,byte_track,kalman_filter,semantic_projection_node}.cpp` 与 `src/cerberus_vision_cpp/include/`（只读引用）
- Produces: 包 `cerberus_sim_vision_ext`，可执行文件 `byte_tracker_node`、`semantic_projection_node`（安装到 `lib/cerberus_sim_vision_ext/`）；节点话题/参数与 src 原版完全一致（`/cerberus/detections`→`/cerberus/tracks`；`/semantic_obstacles`、`/semantic_obstacles_static`、`/semantic_obstacles_disc`）

- [ ] **Step 1: 写失败测试 `sim/scripts/test_vision_ext.py`**

断言 `build/sim/install/cerberus_sim_vision_ext/lib/cerberus_sim_vision_ext/{byte_tracker_node,semantic_projection_node}` 存在可执行；分别以 `timeout 4 ros2 run cerberus_sim_vision_ext <exe>` 启动，退出码为超时（124）或 0，不能是链接错误/立即崩溃（记录 stderr 不含 `error while loading shared libraries` / `symbol lookup`）。

- [ ] **Step 2: 运行测试确认失败**

运行 → FAIL（文件不存在）。

- [ ] **Step 3: 实现 CMake 包**

`package.xml`：`<buildtool_depend>ament_cmake</buildtool_depend>`，依赖 `rclcpp std_msgs sensor_msgs geometry_msgs tf2 tf2_ros cv_bridge OpenCV Eigen3 cerberus_msgs`。`CMakeLists.txt`：
```cmake
cmake_minimum_required(VERSION 3.8)
project(cerberus_sim_vision_ext)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED) ... (全部依赖)
set(VISION_SRC "${CMAKE_CURRENT_SOURCE_DIR}/../../src/cerberus_vision_cpp")
add_executable(byte_tracker_node
  ${VISION_SRC}/src/byte_tracker_main.cpp ${VISION_SRC}/src/byte_tracker_node.cpp
  ${VISION_SRC}/src/byte_track.cpp ${VISION_SRC}/src/kalman_filter.cpp)
target_include_directories(byte_tracker_node PRIVATE ${VISION_SRC}/include)
ament_target_dependencies(byte_tracker_node rclcpp std_msgs cerberus_msgs)
add_executable(semantic_projection_node ${VISION_SRC}/src/semantic_projection_node.cpp)
target_include_directories(semantic_projection_node PRIVATE ${VISION_SRC}/include ${EIGEN3_INCLUDE_DIRS})
ament_target_dependencies(semantic_projection_node cv_bridge rclcpp sensor_msgs std_msgs geometry_msgs tf2 tf2_ros cerberus_msgs)
install(TARGETS byte_tracker_node semantic_projection_node RUNTIME DESTINATION lib/${PROJECT_NAME})
ament_package()
```
（若头文件在 `include/cerberus_vision_cpp/` 下，按实际 include 路径补 `src/cerberus_vision_cpp/include/cerberus_vision_cpp`；不改 src 文件。）

- [ ] **Step 4: 构建并跑测试通过**

`colcon build --base-paths sim ...`；`test_vision_ext.py` → PASS。

- [ ] **Step 5: 提交**

```bash
git add -- sim/vision_ext/CMakeLists.txt sim/vision_ext/package.xml sim/scripts/test_vision_ext.py
git commit -m "sim: build real byte_tracker and semantic_projection in sim package"
```

---

### Task 5: 动态目标模型 + `sim_target_driver` + `sim_detector`

**Files:**
- Create: `sim/models/person_sim/model.sdf`, `sim/models/person_ghost/model.sdf`, `sim/cerberus_sim/scripts/sim_target_driver.py`, `sim/cerberus_sim/scripts/sim_detector.py`
- Modify: `sim/setup.py`（console_scripts + `models/` data_files），`sim/launch/full.launch.py`（`use_person`/`person_*` 分支）
- Test: `sim/scripts/test_detector.py`

**Interfaces:**
- Consumes: `/get_entity_state`、`/set_entity_state`（Task 1）；`/ground_truth/odom`（Task 1）；`/camera/color/*`（Task 2）；`cerberus_msgs/msg/DetectionArray`、`Detection`
- Produces:
  - `person_sim`：圆柱碰撞体半径 0.18、高 1.6（`collision` + 橙色 `visual`），`ghost` 版只有 visual；spawn 高度 z=0.8
  - `sim_target_driver`：参数 `model_name=person_sim`、`speed=0.2`、`pose_topic=/sim/person_pose`、`cmd_topic=/sim/target_cmd`（`geometry_msgs/PoseStamped`，`frame_id=odom`）；20Hz 用 `/set_entity_state` 移动到 `/sim/target_cmd` 目标位置（线性速度限幅 `speed`），20Hz 发布 `/sim/person_pose`（含 yaw）
  - `sim_detector`：参数 `person_pose_topic=/sim/person_pose`、`ground_truth_odom_topic=/ground_truth/odom`、`camera_info_topic=/camera/color/camera_info`、`color_image_topic=/camera/color/image_raw`、`detections_topic=/cerberus/detections`、`confidence=0.9`、`noise_bbox_px=0.0`、`noise_conf=0.0`；内参来自 `camera_info.K`，相机外参用 `odom->base_footprint`（ground truth）叠加固定安装变换 `base_footprint->camera_link`（x=0.176,z 偏移按 URDF，rpy=0）与 `camera_link->camera_optical_frame`（rpy=-pi/2,0,-pi/2）；对圆柱表面 16 方位×4 高度采样点投影取包围盒；`class_id=0`、`class_name="person"`、`track_id=0`、`header.frame_id="camera_optical_frame"`、`header.stamp=图像 stamp`

- [ ] **Step 1: 写失败测试 `sim/scripts/test_detector.py`**

启动 `full.launch.py use_person:=true person_x:=1.5 person_y:=0.0 person_ghost:=false use_slam:=false use_nav:=false use_task:=false use_vision:=true use_voice_sim:=false use_cloud:=false use_mock_cloud:=false use_video:=false use_monitor:=false use_mqtt_broker:=false use_probe:=false use_chassis_driver:=false`；断言：
  - 8s 内收到 `/cerberus/tracks` 至少 3 帧且 `len(detections)>=1`（`byte_tracker_node` 输出）；直接看 `/cerberus/detections` 也有 `class_name=="person"`、`confidence≈0.9`、`0<=x_min<x_max<=320`、`0<=y_min<y_max<=240`，bbox 中心 x 在 `160±35`、高度 60..240；
  - 发 `/sim/target_cmd` 目标 `(1.0, 0.8, 0)`，等 3s，bbox 中心 x 应减小 > 20px（人跑到画面左侧）；同时 `/sim/person_pose` 的 y 接近 0.8（±0.1）；
  - 发目标 `(-1.5, 0, 0)`（机器人身后），3s 后 `/cerberus/detections` 中检测数 == 0 或该帧无 detections；
  - SDF 文本断言：`person_sim/model.sdf` 含 `<collision>`，`person_ghost/model.sdf` 不含 `<collision>`。
  - 若 Task 4 的 vision_ext 不可用，本用例失败即暴露，不用替身。

- [ ] **Step 2: 运行测试确认失败**

- [ ] **Step 3: 实现模型与两个节点**

- SDF 用 `<sdf version="1.6"><model name="person_sim">`；`<link>` 内 collision cylinder `radius 0.18 length 1.6`，visual cylinder 同尺寸橙/红色，`<static>false</static>`；spawn 用 `gazebo_ros spawn_entity.py -file <sdf> -entity <model_name> -x person_x -y person_y -z 0.8`（Timer 3s，`IfCondition(use_person)`）。
- `sim_target_driver`：rclpy；异步 service client 调用 `/set_entity_state`（`gazebo_msgs/srv/SetEntityState`，`state.name=model_name`，`reference_frame="odom"`，pose.position.z=0.8，orientation 绕 z）；以 20Hz timer 维护当前位姿，按 `speed*dt` 朝目标插值；`/sim/person_pose` 用 `frame_id="odom"` 发布当前 x,y（z=0）与 yaw；`/sim/target_cmd` 收到即更新目标。
- `sim_detector`：rclpy；在 `camera_info` 回调中缓存 K；每收到一帧 `image` 计算一次：若最新 person_pose 存在且已收到 ground_truth odom，构造 `T_odom_base`（位置 x,y，yaw）+ `T_base_optical`（由安装偏移与两个旋转组合），对圆柱采样点（半径 0.18、高度 0.05..1.55）变换到光学系，`z>0.05` 投影 `u=fx*x/z+cx, v=fy*y/z+cy`，取 min/max 并裁剪到图像边界，box 宽高 < 4px 则丢弃；写入 `DetectionArray`（`header=image.header`）发布；无有效点发布空 `DetectionArray`（同样 stamp/frame）。
- `full.launch.py`：当 `use_person` 时启用 spawn/Timer(3s) `sim_target_driver`；当 `use_vision` 时 Timer(2s) 起 `sim_camera_bridge` 需要提前（改为 Task 2 起 bridge 始终在 full 启动，本节确认加上）、`sim_detector`、`byte_tracker_node`、`semantic_projection_node`（`use_sim_time=true`；节点参数沿用源码默认）。

- [ ] **Step 4: 构建并跑测试通过**

- [ ] **Step 5: 提交**

```bash
git add -- sim/models sim/cerberus_sim/scripts/sim_target_driver.py sim/cerberus_sim/scripts/sim_detector.py sim/setup.py sim/launch/full.launch.py sim/scripts/test_detector.py
git commit -m "sim: add dynamic person target, detector and real vision pipeline"
```

---

### Task 6: 跟随全链路（检测 → 跟踪 → 语义障碍 → follow_person → 底盘）

**Files:**
- Test: `sim/scripts/test_follow_chain.py`

**Interfaces:**
- Consumes: Task 3 任务层、Task 5 视觉链、`cerberus_task_cpp/config/task_params.yaml`（`follow_distance=1.00`、`min_distance=0.50`、`max_distance=4.0`）
- Produces: 无新文件（仅可能修正 `full.launch.py` 中 vision 节点启动延时/参数）

- [ ] **Step 1: 写失败/验收测试 `sim/scripts/test_follow_chain.py`**

启动 `full.launch.py use_person:=true person_x:=1.6 person_y:=0.0 use_slam:=false use_nav:=false use_task:=true task_mode:=idle follow_force_nav2:=false use_vision:=true use_voice_sim:=false use_cloud:=false use_mock_cloud:=false use_video:=false use_monitor:=false use_mqtt_broker:=false use_probe:=false use_chassis_driver:=false`；断言：
  - 6s 后调 `/cerberus/mode/set_mode` `mode="follow"`，成功；`/cerberus/mode/state` 变 `follow`；
  - 20s 内 `/odom` x 相比初始增加 > 0.15m（向 1.6m 外的人靠近）；同时 `/cerberus/task/status` 出现 state 非空；
  - `/semantic_obstacles` 至少收到 1 帧 PointCloud2，且在 `base_footprint` 系中存在点满足 `hypot(dx,dy)` 在 `0.8..2.5m`（人方向）内；
  - 最终（再等 5s 稳定）机器人到人距离 `d=hypot(px-x, py-y)` 满足 `|d - 1.00| <= 0.35`；`/odom` 线速度 < 0.08 m/s（读取 twist 或 0.5s 位移 < 0.05m）；
  - 切 `idle` 后 2s 内线速度 < 0.03 m/s 或位移 < 0.03m；`/cerberus/task/status` 反映 idle。
  - 断言 cleanup 后无残留。

- [ ] **Step 2: 运行测试确认失败/暴露问题**

首次运行预计因启动时序（vision 节点需在相机之后）或 follow 参数失败；逐项修 `full.launch.py`（Timer 次序：camera bridge 0s、detector/vision_ext 3s、person spawn 3s、task 0s、robot 0s）。

- [ ] **Step 3: 调整直到通过（只改 `sim/`）**

允许为 `follow_person` 调整的仅限 `full.launch.py` 的启动延时与参数覆盖（`follow_force_nav2:=false` 已由 task launch 处理）；不改 src。

- [ ] **Step 4: 跑通测试 + 回归 Task 3 测试**

- [ ] **Step 5: 提交**

```bash
git add -- sim/launch/full.launch.py sim/scripts/test_follow_chain.py
git commit -m "sim: verify person follow chain in full simulation"
```

---

### Task 7: `mock_cloud_server` + 规则配置

**Files:**
- Create: `sim/cerberus_sim/scripts/mock_cloud_server.py`, `sim/config/mock_cloud_rules.yaml`
- Modify: `sim/setup.py`（console_script、`config/` data_files）
- Test: `sim/scripts/test_mock_cloud_server.py`

**Interfaces:**
- Consumes: HTTP POST JSON 客户端（`cloud_gateway_node`，默认 `cloud_url=http://127.0.0.1:8300`）
- Produces: 可执行 `mock_cloud_server`，参数 `--host 127.0.0.1 --port 8300 --rules <yaml> --log <jsonl>`；路由 `POST /chat`、`POST /ask`、`GET /health`；`/chat` 响应 `{"reply","speak","actions","end_session"}`；规则 YAML 结构：
```yaml
rules:
  - match: 进入跟随
    body: {reply: "好的", speak: "好的", actions: [{command_type: "mode.set", args: {mode: "follow"}, priority: 2}], end_session: false}
  - match: 触发回退
    status: 404          # 可选，默认 200；该文本的 /chat 返回 404，迫使 cloud_gateway 回退 /ask
    body: {error: "not found"}
default:
  body: {reply: "收到", speak: "收到", actions: [], end_session: false}
```

- [ ] **Step 1: 写失败测试 `sim/scripts/test_mock_cloud_server.py`**

子进程启动 server（临时端口 18300，日志到临时目录）后 `urllib.request`：
  - `GET /health` → 200 JSON `{"ok": true}`；
  - `POST /chat` body `{"robot_id":"cerberus_01","session":"s1","text":"进入跟随","context":{}}` → 200，`actions[0].command_type=="mode.set"` 且 `actions[0].args.mode=="follow"`；
  - `POST /chat` text `"随便聊聊"` → 200，`reply=="收到"`、`actions==[]`；
  - `POST /chat` text `"触发回退"` → HTTP 404；
  - `POST /ask` body `{"text":"x"}` → 200 JSON 含非空 `answer`（同时含 `reply` 兼容字段，取 `cloud_gateway` `/ask` 回退解析字段，实现前先 grep `src/cerberus_cloud_cpp/src/cloud_gateway_node.cpp` 第 1037 行后的字段名）；
  - 日志 jsonl 每行含 `path`、`text`、`matched`；进程 SIGTERM 后退出码 0/正常清理。

- [ ] **Step 2: 运行测试确认失败**

- [ ] **Step 3: 实现 server**

用标准库 `http.server.ThreadingHTTPServer` + `BaseHTTPRequestHandler`（避免额外依赖）；规则按 `match in text` 顺序匹配第一条；记录 `sim/logs/mock_cloud_requests.jsonl`（追加，flush）；支持 `--once` 不必要；`signal.SIGTERM` 优雅退出。

- [ ] **Step 4: 构建并跑测试通过**

- [ ] **Step 5: 提交**

```bash
git add -- sim/cerberus_sim/scripts/mock_cloud_server.py sim/config/mock_cloud_rules.yaml sim/setup.py sim/scripts/test_mock_cloud_server.py
git commit -m "sim: add local mock cloud HTTP server with rule config"
```

---

### Task 8: `sim_voice_text` + 真实 `cloud_gateway_node` 闭环

**Files:**
- Create: `sim/cerberus_sim/scripts/sim_voice_text.py`
- Modify: `sim/setup.py`（console_script），`sim/launch/full.launch.py`（`use_mock_cloud`、`use_voice_sim`、`use_cloud` 分支）
- Test: `sim/scripts/test_voice_cloud.py`

**Interfaces:**
- Consumes: `/cerberus/voice/status`（JSON string，字段 `state/text/window`）、`/cerberus/mode/set_mode`（`cerberus_msgs/srv/SetMode`）、`/cerberus/voice/reply`、`/cerberus/voice/gateway_state`、`/cerberus/voice/release_mic`（`std_srvs/srv/SetBool`）
- Produces: 节点 `sim_voice_text`；订阅 `/sim/voice_input`（`std_msgs/String`）；发布 `/cerberus/voice/text`（纯文本）、`/cerberus/voice/intent`（JSON `{"text","mode"}`）、`/cerberus/voice/status`（JSON）、`/cerberus/voice/level`（5Hz JSON 占位 `{"rms":0.05,"peak":0.1,"dbfs":-20.0}`）；参数 `local_commands`（JSON 字符串，默认 `{"开始跟随":"follow","跟随":"follow","停下":"idle","停止":"idle","待命":"idle"}`）；收到文本流程：
  1. 发布 `/cerberus/voice/text`；
  2. 命中 `local_commands` 关键词 → 发布 status `{"state":"cmd"}`、intent、调用 `/cerberus/mode/set_mode`（`mode=<mode>, vision_enabled=true, enable_classes=[]`）；
  3. 未命中 → 先发布 status `{"state":"awake","window":6.0}`，再发布 status `{"state":"consult","text":<文本>,"window":6.0}`；
  4. 提供 `/cerberus/voice/release_mic` 服务返回 success=true；收到 `/cerberus/voice/reply` 后发布 status `{"state":"speaking"}` 再 `{"state":"awake","window":6.0}`。

- [ ] **Step 1: 写失败测试 `sim/scripts/test_voice_cloud.py`**

启动 full：`use_slam:=false use_nav:=false use_task:=true task_mode:=idle follow_force_nav2:=false use_vision:=false use_person:=false use_voice_sim:=true use_cloud:=true use_mock_cloud:=true use_video:=false use_monitor:=false use_mqtt_broker:=false use_probe:=false use_chassis_driver:=false`；断言：
  - `/cerberus/mode/set_mode`、`/cerberus/voice/release_mic` 服务存在；mock cloud GET `127.0.0.1:8300/health` 200；
  - 发 `/sim/voice_input` "开始跟随" → 收到 `/cerberus/voice/text`=="开始跟随"、`/cerberus/voice/intent` JSON mode=="follow"、2s 内 `/cerberus/mode/state` 含 `follow`；
  - 调 service 切回 idle；发 `/sim/voice_input` "进入跟随"（mock 规则返回 mode.set follow）→ mock 日志出现该请求文本，`/cerberus/voice/reply` 收到 `"好的"`，3s 内 `/cerberus/mode/state` 含 `follow`；全过程无需提前手动发 awake（验证 Review Focus 顺序）；
  - 调 service 切回 idle；发 `/sim/voice_input` "触发回退" → mock 日志先有 `/chat`（404）再有 `/ask` 请求，`/cerberus/voice/reply` 收到 `/ask` 的 answer 文本；
  - `/cerberus/voice/gateway_state` 至少收到 1 帧。
  - 启动日志中 cloud_gateway 无 aplay/ffmpeg/edge-tts 致命错误（存在 warning 允许）。

- [ ] **Step 2: 运行测试确认失败**

- [ ] **Step 3: 实现 `full.launch.py` 分支与 `sim_voice_text.py`**

- `use_mock_cloud`：ExecuteProcess 启动 `mock_cloud_server`（`--port 8300 --rules <share>/config/mock_cloud_rules.yaml --log <sim logs>`；share 路径用 `get_package_share_directory('cerberus_sim')`；日志目录默认 `/home/yuhao9/cerberus/sim/logs` 可用参数 `log_dir` 覆盖）。
- `use_cloud`：Node `cerberus_cloud_cpp/cloud_gateway_node` name `cloud_gateway`，参数：`cloud_url=http://127.0.0.1:8300`、`tts_engine=none`、`enabled=true`、`chat_enabled=true`、`confirm_required=false`、`maps_dir=''`、`odom_topic=/odometry/filtered`、`odom_fallback_topic=/odom`；Timer 4s。
- `use_voice_sim`：Node `sim_voice_text` Timer 1s。
- 注意 `SetMode` 请求字段 `vision_enabled` 按 mode_manager 实现可能要求特定组合；若 service 报错，可从 `src/cerberus_task_cpp/src` 对应源文件确认请求处理（只读）后修正请求。
- 测试中 mock cloud 日志路径从 `sim/logs/mock_cloud_requests.jsonl` 读取（启动前删除旧文件）。

- [ ] **Step 4: 构建并跑测试通过**

- [ ] **Step 5: 提交**

```bash
git add -- sim/cerberus_sim/scripts/sim_voice_text.py sim/setup.py sim/launch/full.launch.py sim/scripts/test_voice_cloud.py
git commit -m "sim: wire simulated voice input to real cloud gateway and mock cloud"
```

---

### Task 9: 真实 `mjpeg_relay` 视频链路验证

**Files:**
- Modify: `sim/launch/full.launch.py`（`use_video` 分支）
- Test: `sim/scripts/test_video_relay.py`

**Interfaces:**
- Consumes: `/camera/color/image_raw`（Task 2）、真实 `cerberus_video_cpp/mjpeg_relay`
- Produces: HTTP `127.0.0.1:8090`：`GET /health`、`GET /snapshot`、`GET /stream`；启动参数 `topic=/camera/color/image_raw`、`host=127.0.0.1`、`port=8090`

- [ ] **Step 1: 写失败测试 `sim/scripts/test_video_relay.py`**

启动 full 最小集（`use_video:=true`，其余业务开关 false，`use_task:=false`，`use_slam:=false`，`use_nav:=false`）；等待 HTTP 监听后断言：
  - `GET /health` 200，JSON 可解析（字段以源码为准，至少 `total` 在两次请求间增长或 `topic` 为 `/camera/color/image_raw`）；
  - `GET /snapshot` 200、`Content-Type` 含 `image/jpeg`、body 前 2 字节 `\xff\xd8`、长度 > 1000；间隔 0.6s 取两次，第二次 body 不同（帧在更新）；
  - `cleanup` 后 8090 端口释放。

- [ ] **Step 2: 运行测试确认失败**

- [ ] **Step 3: 在 `full.launch.py` 添加 video Node**

`Node(package='cerberus_video_cpp', executable='mjpeg_relay', name='mjpeg_relay', parameters=[{'use_sim_time': use_sim_time, 'host':'127.0.0.1','port':8090,'topic':'/camera/color/image_raw'}], condition=IfCondition(use_video))`（Timer 2s）。`use_video` 默认在最终为 true；本任务实现时设默认 `true` 但其他尚未实现节点仍 false，到 Task 15 统一为最终默认。

- [ ] **Step 4: 跑测试通过**

- [ ] **Step 5: 提交**

```bash
git add -- sim/launch/full.launch.py sim/scripts/test_video_relay.py
git commit -m "sim: verify real mjpeg relay on camera color stream"
```

---

### Task 10: `mini_mqtt_broker` 与最小客户端

**Files:**
- Create: `sim/cerberus_sim/scripts/mini_mqtt_broker.py`
- Modify: `sim/setup.py`（console_script）
- Test: `sim/scripts/test_mini_mqtt_broker.py`

**Interfaces:**
- Consumes: 真实 `libmosquitto` 客户端（`monitor_node` / `remote_bridge`）标准 MQTT 3.1.1
- Produces: 可执行 `mini_mqtt_broker --host 127.0.0.1 --port 1883 --log <jsonl>`；函数 `mqtt_publish(host, port, topic, payload: bytes, qos=1) -> None`、`mqtt_subscribe_once(host, port, topic, timeout) -> list[tuple[topic, bytes]]`（给测试/脚本复用，放同模块）；支持匿名 CONNECT/CONNACK、SUBSCRIBE/SUBACK（`#`/`+` 通配）、PUBLISH QoS0/QoS1（收 QoS1 回 PUBACK，转发时按订阅 QoS/最小 1 处理）、PINGREQ/PINGRESP、DISCONNECT；每收到 PUBLISH 写一行 JSON `{"topic","payload","qos","retain"}` 到日志

- [ ] **Step 1: 写失败测试 `sim/scripts/test_mini_mqtt_broker.py`**

子进程启动 broker（端口 18830、临时日志），用 raw socket 客户端：
  - 逐字节发送 CONNECT 报文（分 8 次 write，每次 1-3 字节）→ 200ms 内收到 CONNACK（`20 02 00 00`）；
  - client A SUBSCRIBE `cerberus/+/task_status` QoS1 → SUBACK；
  - client B 用 `mqtt_publish(..., topic='cerberus/cerberus_01/task_status', payload=b'{"state":"idle"}', qos=1)` → B 收到 PUBACK；A 收到 PUBLISH，topic/payload 完全一致；
  - 不匹配主题（`cerberus/cerberus_01/position` 发到只订阅 `task_status` 前的匹配检查）不投递给 A；
  - 日志 jsonl 含该条发布；SIGTERM 退出。

- [ ] **Step 2: 运行测试确认失败**

- [ ] **Step 3: 实现 broker**

单文件 `asyncio`（或 `selectors`）TCP server：
  - 报文解析：读取固定头（type/flags + remaining length 变长编码）后精确读取剩余字节（处理 TCP 分片/粘包）；CONNECT 解析并回 CONNACK `\x20\x02\x00\x00`（忽略 username/password）；SUBSCRIBE 解析 packet_id + topic filters/qos，回 SUBACK；PUBLISH QoS1 回 PUBACK；转发给匹配订阅者时 QoS0（或与订阅一致的 QoS1 但发给 mosquitto 客户端时 QoS1 需要 packet_id，mosquitto 兼容两种；为简单统一按订阅请求的 QoS 发送并生成 packet_id，若订阅 QoS=0 发 QoS0；QoS1 用 packet_id）。订阅客户端无需等待/处理 PUBACK（读掉即可）。
  - 注意 libmosquitto 可能发 `CONNECT` 带 protocol name `MQTT`、clean session、keepalive 60；可能发 `PUBLISH` 带 packet_id；`SUBSCRIBE` 里可带多 topic。
  - `mqtt_publish` 用标准 socket 实现最小客户端：CONNECT → 等 CONNACK → PUBLISH(qos1 等 PUBACK / qos0 直接) → DISCONNECT；`mqtt_subscribe_once`：CONNECT → SUBSCRIBE → 等 SUBACK → 等一条 PUBLISH 后返回（或超时返回空）。

- [ ] **Step 4: 构建并跑测试通过**

- [ ] **Step 5: 提交**

```bash
git add -- sim/cerberus_sim/scripts/mini_mqtt_broker.py sim/setup.py sim/scripts/test_mini_mqtt_broker.py
git commit -m "sim: add minimal MQTT 3.1.1 broker and client helpers"
```

---

### Task 11: `monitor_node` + `remote_bridge` MQTT 全链路

**Files:**
- Modify: `sim/launch/full.launch.py`（`use_mqtt_broker`、`use_monitor` 分支）
- Test: `sim/scripts/test_remote_mqtt.py`

**Interfaces:**
- Consumes: Task 10 broker/客户端；真实 `cerberus_monitor_cpp` 两个可执行文件（参数见 `monitor_params.yaml` 与 `monitor.launch.py`）；Task 3 任务层；`/cerberus/remote/feedback`
- Produces: full 模式下 `broker_host=127.0.0.1`、`broker_port=1883`、`device_id=cerberus_01`、`qos=1`、`username=''`、`password=''`、`position_interval=1.0`、`telemetry_interval=1.0`、`with_bridge=true` 的 monitor/bridge 节点

- [ ] **Step 1: 写失败测试 `sim/scripts/test_remote_mqtt.py`**

启动 full 最小集：`use_slam:=false use_nav:=false use_task:=true task_mode:=idle follow_force_nav2:=false use_vision:=false use_person:=false use_voice_sim:=false use_cloud:=false use_mock_cloud:=false use_video:=false use_monitor:=true use_mqtt_broker:=true use_probe:=false use_chassis_driver:=false`；断言：
  - broker 日志（`sim/logs/mqtt_broker.jsonl`，启动前删）在 8s 内出现 topic `cerberus/cerberus_01/task_status` 与 `cerberus/cerberus_01/position`；
  - ROS 节点订阅 `/cerberus/remote/feedback`；用 `mqtt_publish` 向 `cerberus/cerberus_01/command` 发：
    `{"msg_id":"m-get","ts":<now>,"ttl_ms":5000,"priority":2,"command_type":"mode.get","args":{}}` → 反馈中 `type=="ack"`、`msg_id=="m-get"`、`ok==true`；
    `{"msg_id":"m-set","...,"command_type":"mode.set","args":{"mode":"follow"}}` → ack ok true，且 2s 内 `/cerberus/mode/state` 含 `follow`（随后经 service 切回 waypoint 或 idle 再继续）；
    `teleop.enable`（args `{"max_v":0.2,"max_w":0.5}`）→ ack ok；随后以 20Hz 持续 1.5s 发 `teleop.cmd`（args `{"vx":0.12,"wz":0.0}`，每次新 `msg_id`）→ `/odom` x 位移 > 0.05m；最后 `teleop.disable` → ack ok，`/cerberus/mode/state` 回到 `idle`；
    畸形 JSON 一次（`{bad`）→ broker/进程不崩，随后再发 `mode.get` 仍能 ack。
  - 说明：`teleop.enable` 需要 task 层 `teleop` 模式（source `cmd_vel_teleop`）与 xacro 订阅 `cmd_vel_mux`，在无 chassis_driver 时由 Task 3 配置成立。

- [ ] **Step 2: 运行测试确认失败**

- [ ] **Step 3: 在 `full.launch.py` 启动 broker 与 monitor/bridge**

broker：ExecuteProcess（`--host 127.0.0.1 --port 1883 --log <log_dir>/mqtt_broker.jsonl`，先删旧日志或 broker 启动时截断）。
monitor/bridge：直接 `Node(package='cerberus_monitor_cpp', executable='monitor_node', name='cerberus_monitor', parameters=[{'use_sim_time': ..., 'broker_host':'127.0.0.1','broker_port':1883,'device_id':'cerberus_01','mqtt_topic_prefix':'cerberus','qos':1,'keepalive':30,'position_interval':1.0,'task_status_topic':'/cerberus/task/status','odom_topic':'odom','task_command_topic':'task_command'}], respawn=True, respawn_delay=2.0)` 和 `remote_bridge`（同 broker/device 参数 + `teleop_topic='cmd_vel_teleop'`、`teleop_mode='teleop'`、`indoor_mode='waypoint'`、`telemetry_interval=1.0`、`odom_topic='odom'`、`mode_service`/`estop_service` 等用默认值）；Timer 6s。注意 rclcpp 参数类型：int/bool/float 用 `ParameterValue(..., value_type=...)` 或直接 Python 类型。
（可改用 `IncludeLaunchDescription(cerberus_monitor_cpp/launch/monitor.launch.py)` 传 launch 参数，二选一；若 include 无法注入 `use_sim_time`/`telemetry_interval` 则直接 Node。）

- [ ] **Step 4: 跑测试通过**

- [ ] **Step 5: 提交**

```bash
git add -- sim/launch/full.launch.py sim/scripts/test_remote_mqtt.py
git commit -m "sim: wire real monitor and remote bridge through local MQTT broker"
```

---

### Task 12: 真实 `ros_probe_cpp --read-only` HTTP 验证

**Files:**
- Modify: `sim/launch/full.launch.py`（`use_probe` 分支）
- Test: `sim/scripts/test_probe_http.py`

**Interfaces:**
- Consumes: 真实 `cerberus_probe_cpp/ros_probe_cpp` CLI `--host 127.0.0.1 --port 8095 --read-only`（`/health`、`/status`、`/pose`、`/scan.json`、`/system`、`/modules`、`/map/meta`、`/map.png`、`/poi.json`）
- Produces: full 模式下 probe 监听 `127.0.0.1:8095`，只读

- [ ] **Step 1: 写失败测试 `sim/scripts/test_probe_http.py`**

启动 full 最小集：`use_probe:=true use_slam:=true use_nav:=false use_task:=false use_vision:=false use_person:=false use_voice_sim:=false use_cloud:=false use_mock_cloud:=false use_video:=false use_monitor:=false use_mqtt_broker:=false use_chassis_driver:=false`（slam 提供 `/map` 与 `map->odom`）；等 `/map` 有数据后断言：
  - `GET /health` 200；`GET /status` 200 JSON；`GET /pose` 200 JSON 含位置字段（对照 `/odom` 位置差 <0.5m，或为 map 系则 <1.0m）；`GET /scan.json` 200 JSON；`GET /system` 200 JSON；`GET /modules` 200 JSON；
  - `GET /map/meta` 200 JSON；`GET /map.png` 200、Content-Type image/png、前 8 字节 PNG 签名；
  - `POST /modules`（body `{"name":"x","action":"start"}` 任意合理 body）→ 非 2xx 或 JSON `ok==false`（只读模式拒绝），且进程存活；随后 `GET /health` 仍 200。
  - 若具体路由在源码中字段名不同，测试按源码实际响应结构做最小结构断言（键存在即可）。

- [ ] **Step 2: 运行测试确认失败**

- [ ] **Step 3: 在 `full.launch.py` 添加 probe**

`ExecuteProcess(cmd=['ros_probe_cpp','--host','127.0.0.1','--port','8095','--read-only'], condition=IfCondition(use_probe))`（或 Node(package='cerberus_probe_cpp', executable='ros_probe_cpp', arguments=[...]) 如 launch 可定位可执行文件）；Timer 5s；参数 `use_sim_time` 由 ROS 参数不适用（C++ main 可能不解析）——只读接口基于 TF/odom，足够。

- [ ] **Step 4: 跑测试通过**

- [ ] **Step 5: 提交**

```bash
git add -- sim/launch/full.launch.py sim/scripts/test_probe_http.py
git commit -m "sim: verify real probe HTTP read-only endpoints in sim"
```

---

### Task 13: 固件行为模型内核 + pty 虚拟固件

**Files:**
- Create: `sim/config/firmware.yaml`, `sim/cerberus_sim/firmware_model.py`, `sim/cerberus_sim/scripts/sim_chassis_firmware.py`
- Modify: `sim/setup.py`（console_script `sim_chassis_firmware`，安装 `config/`）
- Test: `sim/scripts/test_firmware_model.py`

**Interfaces:**
- Consumes: `x5_protocol.py`（`build_up`、`parse_down`、`FrameStreamParser`、`UpFrame`、`DownCmd`、`CMD_ENABLE/CMD_CLEAR_ESTOP/CMD_CLEAR_FAULT/CMD_ESTOP_LATCH`、`FLAG_*`、`STATE` 编码）
- Produces:
  - `FirmwareConfig` dataclass 字段：`deadband_mmps=0`、`accel_mmps2=500`、`decel_mmps2=1000`、`pivot_scale=0.5`、`max_wheel_mmps=500`、`link_timeout_ms=500`、`default_ttl_10ms=20`、`noise_mmps=0`、`odom_scale=1.0`、`stall_left=False`、`stall_right=False`；`sim/config/firmware.yaml` 两段 `ideal:`（全零/1.0）与 `physical:`（`deadband_mmps: 80`、`noise_mmps: 15`、`odom_scale: 1.04`、其余同上）
  - `FirmwareModel(cfg: FirmwareConfig)`：属性 `state`、`flags`、`out_left`、`out_right`、`estop_latched`、`fault_code`；方法 `on_command(cmd: DownCmd, now: float) -> None`、`step(dt: float, now: float, enc_left: float, enc_right: float, yaw_deg: float = 0.0, batt_mv: int = 11800, batt_pct: int = 85) -> UpFrame`；`build_up(seq: int, up: UpFrame) -> bytes` 或 `step` 直接返回 `UpFrame` 由进程调用 `x5_protocol.build_up`
  - 行为：`CMD_ENABLE` 才出力；`CMD_ESTOP_LATCH` 立即锁存 ESTOP（state=4, flags 含 FLAG_ESTOP），只有 `CMD_ENABLE|CMD_CLEAR_ESTOP` 且链路有效才解除；`CMD_CLEAR_FAULT` 清 fault；命令 TTL（`ttl_10ms==0→20`，夹在 `[5,100]`）过期→目标 0；`now - last_cmd > link_timeout_ms/1000` → state=3 LINK_LOST、flags 去 MOTION_EN、出力 0（恢复需新合法命令）；目标先夹 ±500，反向保护（当前 `out_*` 与之反向且编码器该轮仍在同向转动 `>5mm/s` 时不反向，保持 0/当前减速），原地转向（左右目标异号）时目标乘 `pivot_scale`；按加/减速斜坡积分；`physical` 下 `|target| < deadband_mmps` 则该轮出力 0；`noise_mmps>0` 时对上报编码器速度叠加 `N(0, noise_mmps)` 并乘 `odom_scale`（`ideal` 不叠加）；堵转选项强制上报该轮编码器 0；`build_up` 产生 100Hz 上行帧（`flags` 含 `LINK_OK|MOTION_EN`，state/flags 按状态）
  - `sim_chassis_firmware` 进程：参数 `pty_link=/tmp/cerberus_chassis_pty`、`firmware_model=ideal`、`config_file=<share>/config/firmware.yaml`、`ground_truth_odom_topic=/ground_truth/odom`、`sim_cmd_topic=/cmd_vel_sim`、`track_mm=324`、`stall_left=False`、`stall_right=False`、`use_sim_time=true`；创建 pty（`pty.openpty()` + 原始模式），`os.symlink(os.ttyname(slave), pty_link)`（先删旧链接）；100Hz 读 master 字节喂 `FrameStreamParser(expect="down")` 解析命令并写 `build_up` 60 字节帧；50Hz 发布 `/cmd_vel_sim`（由 `out_left/out_right` 换算 `v=(l+r)/2/1000`, `w=(r-l)/track_mm*1000`）；订阅 `/ground_truth/odom`：从 `twist` 线速度/角速度或位姿差分得到左右轮编码器速度（`v±w*track/2`，mm/s），yaw 取四元数 yaw 转度作为 IMU 姿态；从端关闭（master `OSError`/EIO）不退出，重建 pty 与 symlink 继续。

- [ ] **Step 1: 写失败单测 `sim/scripts/test_firmware_model.py`**

不依赖 ROS/Gazebo，直接 import `cerberus_sim.firmware_model`：
  1. ideal：`FirmwareConfig()`；`on_command(DownCmd(seq=1, flags=CMD_ENABLE, ttl_10ms=100, target_left=200, target_right=200), now=1.0)`；连续 `step(0.02, now, enc=0,0)` 5 次（0.1s）后 `out_left` 在 `40..60` 之间（斜坡 500mm/s² × 0.1s=50）；25 次（0.5s）后 `out_left==200`；`step` 返回 `UpFrame.state==2`、`flags & FLAG_MOTION_EN`；
  2. 限幅：目标 800→`out<=500`；原地转向：目标 -500/+500 → `abs(out_left)<=250` 且 `abs(out_right)<=250`；
  3. TTL：命令 `ttl_10ms=5`（50ms）后 `step(0.02,...)` 直到 0.12s → 输出开始减速；0.5s 无新命令 → `state==3`（LINK_LOST）、`flags` 无 `MOTION_EN`、`out==0`；
  4. 急停锁存：发 `CMD_ENABLE|CMD_ESTOP_LATCH` → `state==4`、`estop_latched`、后续只发 `CMD_ENABLE` 仍 ESTOP；发 `CMD_ENABLE|CMD_CLEAR_ESTOP` → 恢复 `state==2`；
  5. physical 死区：`FirmwareConfig(deadband_mmps=80)`，目标 50/50 → 多步后 `out_left==0`；目标 120/120 → 最终 120；
  6. 反向保护：先使 `out_left` 达 +150 且 `enc_left=150`，发目标 -200 → 一步后 `out_left>=0`（不反向）；当 `enc_left=0` 后继续步进可到负值；
  7. odom_scale：`FirmwareConfig(odom_scale=1.04)` 上报 `speed_left == round(enc_left*1.04)`（允许 ±2 噪声须把 `noise_mmps` 设 0 后断言精确）；堵转 `stall_left=True` 时上报 `speed_left==0`；
  8. 用 `parse_up(build_up(...))` 校验生成帧可被 `x5_protocol` 解析且 CRC 正确。

- [ ] **Step 2: 运行测试确认失败**

`ROS_DOMAIN_ID=0 /usr/bin/python3 sim/scripts/test_firmware_model.py` → FAIL（module missing）。

- [ ] **Step 3: 实现 `firmware_model.py` 与 `sim_chassis_firmware.py`**

模型按 Interfaces 条目实现；注意 `step` 内按 `dt` 积分斜坡：`accel_mmps2`/`decel_mmps2` 朝目标逼近；反向保护判断用上一拍 `out_*` 与编码器方向；`state` 优先级 ESTOP > LINK_LOST/FAULT > RUN/DISABLED。进程端 `sim_chassis_firmware`：
  - 初始 `blank`/无命令 → state=1（DISABLED）或 0（BOOT→DISABLED）；收到 ENABLE 命令后才 RUN；
  - 若 `firmware_stall` 等参数/launch 映射：full launch 中 `firmware_stall:="left|right|both"` 转为 `stall_left/stall_right`；
  - pty master 非阻塞可用 `select`/线程读；写失败捕获 `OSError` 后进入重建流程（关闭旧 fd、重建 pty/symlink、清 `FrameStreamParser`）；读线程同理；
  - ROS 部分：`/ground_truth/odom` 尚未到达时编码器=0、yaw=0，不影响进程存活；`/cmd_vel_sim` 用 `geometry_msgs/Twist`。

- [ ] **Step 4: 构建并跑单测通过；再用进程冒烟**

在 `test_firmware_model.py` 第二部分：启动 `ros2 run cerberus_sim sim_chassis_firmware`（mode ideal）子进程（带 `use_sim_time:=false` 经 `--ros-args -p`），等待 1s 断言 `/tmp/cerberus_chassis_pty` 存在；用 `os.open` 打开从端并 `read` 只读；关闭从端，0.8s 后断言进程仍存活且 symlink 存在；重新打开从端读 100 字节，应能收到帧头 `AA 55`（2s 内），随后 SIGTERM 退出（清理脚本）。若非 ROS 参数直接 CLI 不支持，用 `--ros-args -p` 标准方式。

- [ ] **Step 5: 提交**

```bash
git add -- sim/config/firmware.yaml sim/cerberus_sim/firmware_model.py sim/cerberus_sim/scripts/sim_chassis_firmware.py sim/setup.py sim/scripts/test_firmware_model.py
git commit -m "sim: add firmware behavior model and pty-based virtual chassis firmware"
```

---

### Task 14: 真实 `chassis_driver` 与 Gazebo 闭环（ideal / physical / estop / 堵转 / 里程计误差）

**Files:**
- Modify: `sim/launch/full.launch.py`（`use_chassis_driver`、`firmware_model`、`driver_compensation`、`firmware_stall` 分支，启动 firmware + chassis_driver）
- Test: `sim/scripts/test_chassis_closed_loop.py`

**Interfaces:**
- Consumes: Task 1 xacro/robot 参数；Task 13 firmware 进程；真实 `cerberus_chassis_cpp/chassis_driver`（`cerberus_chassis_cpp/config/params.yaml` 只读作为默认参数文件）；`/chassis/estop`、`/chassis/clear_fault`
- Produces: full 模式底盘栈：
  - Timer 0s 起 `sim_chassis_firmware`（args/params：`firmware_model`、`config_file`、`stall_left/stall_right` 由 `firmware_stall` 映射、`pty_link=/tmp/cerberus_chassis_pty`、`ground_truth_odom_topic=/ground_truth/odom`、`sim_cmd_topic=/cmd_vel_sim`）
  - Timer 2s 起 `chassis_driver`：参数 `params.yaml` + 覆盖 `port=/tmp/cerberus_chassis_pty`、`publish_tf=true`、`lidar_watchdog_enabled=false`（仿真无 ydlidar 驱动发 /scan 延迟不影响，若 watchdog 会误停车则关）、当 `driver_compensation` 解析为 false 时覆盖 `wheel_deadband_mmps=0.0`、`wheel_deadband_floor_mmps=0.0`、`wheel_dither_enabled=false`、`deadband_online_enabled=false`；true 时不覆盖死区/dither（保留 params.yaml 默认 110/20/true/true）；`driver_compensation` 为空时：`firmware_model==ideal` → false，否则 true；remap `cmd_vel:=cmd_vel_mux`
  - robot include 参数：`odom_topic:=/ground_truth/odom`、`use_odom_tf:=false`、`enable_imu:=false`、`cmd_vel_topic:=cmd_vel_sim`

- [ ] **Step 1: 写失败测试 `sim/scripts/test_chassis_closed_loop.py`**

分 4 个子用例（同脚本顺序执行、每个独立 launch/cleanup，失败记 FAIL 继续汇总）：
  A. ideal 闭环：启动 full 最小集 `use_chassis_driver:=true firmware_model:=ideal driver_compensation:=false use_slam:=false use_nav:=false use_task:=true task_mode:=idle use_vision:=false use_person:=false use_voice_sim:=false use_cloud:=false use_mock_cloud:=false use_video:=false use_monitor:=false use_mqtt_broker:=false use_probe:=false`；断言：8s 内 `/odom`≥5Hz、`/imu`≥5Hz、`/ultrasonic/left|center|right` 出现、`/battery_state` 出现、`/diagnostics` 出现；TF `odom->base_footprint` 存在；`/ground_truth/odom` 也存在；`/get_entity_state` 正常。调 set_mode `waypoint`，以 10Hz 发 `/cmd_vel` `linear.x=0.2` 2.0s 后发 0；断言 `/ground_truth/odom` x 位移 >0.15m、`/odom` x 位移 >0.10m、两者位置差 <0.25m。调用 `/chassis/estop` `data=true`；等待 0.5s 后发 `/cmd_vel` 0.2 1.0s，断言位移 <0.04m；再调 `/chassis/estop` `data=false`（或 `/chassis/clear_fault` 若驱动需要）等待 0.5s 后发 0.2 1.5s，断言位移 >0.08m；最后发 0。
  B. physical 死区与补偿：启动同 A 但 `firmware_model:=physical driver_compensation:=false`；调 mode waypoint，发 `/cmd_vel` `linear.x=0.025` 2.0s → `/ground_truth/odom` 位移 <0.01m（固件死区 80mm/s 挡住 25mm/s 轮速目标）。再单独启动 `firmware_model:=physical driver_compensation:=true`（或同一次 launch 中如何切换? 需两次 launch；为省时只把 driver_compensation 版本用同数据/更短）。先验证 false 后 cleanup，再启 true，发 0.025 2.0s → 位移 >0.02m（driver 死区补偿把轮速抬到 ≥110mm/s 并 dither，固件能走）。每个子用例记录位移 JSON。
  C. physical 里程计误差：启 `firmware_model:=physical driver_compensation:=false`（odom_scale=1.04）；发 cmd 0.2 2.0s；断言 `/odom` x 位移与 `/ground_truth/odom` x 位移之比在 `[1.02, 1.12]`（说明编码器比例误差进入真实里程计积分）。
  D. 堵转：启 `firmware_model:=ideal firmware_stall:=both`；发 cmd 0.2 1.5s；断言 `/ground_truth/odom` 位移 >0.1m 但 `/odom` 位移 <0.03m（编码器上报 0，真实底盘驱动认为没动）。
  所有子用例超时 60s；结果写 `sim/logs/chassis_closed_loop_result.json`。

- [ ] **Step 2: 运行测试确认失败**

- [ ] **Step 3: 实现 full.launch.py 底盘分支与必要修正**

- 注意 `/odom` 初始无 p3d 发布者：`odom_tf` 不启动，TF 由 `chassis_driver` 的 `publish_tf` 发出（需确认驱动 `publish_tf` 参数存在并发布 `odom->base_footprint`；若发布的是 `odom->base_link`，在 full.launch 加静态/重映射？以驱动源码只读确认为准，必要时通过 launch 参数或 static_transform_publisher 补 `base_link->base_footprint`）。
- 如 `chassis_driver` 对 `/imu` 的 frame_id 或 `use_sim_time` 有差异，按实际日志修正 full.launch 参数；不改 src。
- 处理 pty 启动竞争：`sim_chassis_firmware` 先起（Timer 0），`chassis_driver` Timer 2s；cleanup 删除 symlink。

- [ ] **Step 4: 跑测试通过 + 回归 Task 3 测试（非底盘路径不受影响）**

- [ ] **Step 5: 提交**

```bash
git add -- sim/launch/full.launch.py sim/scripts/test_chassis_closed_loop.py
git commit -m "sim: close the loop between chassis_driver, virtual firmware and Gazebo"
```

---

### Task 15: 统一回归脚本、默认开关收口、README 与最终验收

**Files:**
- Create: `sim/scripts/full_regression.py`
- Modify: `sim/launch/full.launch.py`（把所有已实现模块默认值定为设计默认：除 `use_person=false`、`gui=false`、`driver_compensation=''` 外均为 true；`use_mock_cloud`/`use_mqtt_broker` 跟随对应使能默认 true）、`sim/README.md`
- Test: Task 15 无新增用例；运行 `sim/scripts/full_regression.py --only <fast>` + 第一阶段 `sim_smoke.py`、`sim_nav_test.py`

**Interfaces:**
- Consumes: 全部 `sim/scripts/test_*.py`
- Produces: `full_regression.py`（按顺序运行所有第二阶段测试 + 两个第一阶段测试，逐个前/后清理，汇总 PASS/FAIL 到 `sim/logs/full_regression_result.json`，任何失败 return 1；支持 `--only test_a,test_b` 与 `--skip-nav`）；README 新章节

- [ ] **Step 1: 实现 `sim/scripts/full_regression.py`**

测试顺序：`test_robot_launch_args.py`、`test_camera_bridge.py`、`test_full_task_smoke.py`、`test_vision_ext.py`、`test_detector.py`、`test_follow_chain.py`、`test_mock_cloud_server.py`、`test_voice_cloud.py`、`test_video_relay.py`、`test_mini_mqtt_broker.py`、`test_remote_mqtt.py`、`test_probe_http.py`、`test_firmware_model.py`、`test_chassis_closed_loop.py`、`sim_smoke.py`、`sim_nav_test.py`；每项 `subprocess.run([sys.executable, path], timeout=..., capture_output=True)`（超时 240s/项，nav 300s），失败打印最后 20 行 stdout/stderr；`--only` 逗号匹配文件名 stem。实现脚本本身需实测能跑 `--only test_mock_cloud_server,test_mini_mqtt_broker`。

- [ ] **Step 2: 收口 full.launch.py 默认参数**

把 `use_vision/use_voice_sim/use_cloud/use_mock_cloud/use_video/use_monitor/use_mqtt_broker/use_probe/use_chassis_driver` 默认改成 `true`，`use_slam/use_nav/use_task=true`、`task_mode=idle`、`follow_force_nav2=false`、`firmware_model=ideal`、`driver_compensation=''`、`use_person=false`。检查默认启动 `ros2 launch cerberus_sim full.launch.py` 在 cleanup 后能起（手动 smoke：等 15s 看进程存活与 `/status` 就绪，再 cleanup）；若有端口冲突/顺序问题修 Timer。

- [ ] **Step 3: 更新 `sim/README.md`**

新增：full 启动命令（默认全链路，无头）、各 launch 开关表、mock 云端/MQTT/probe/视频端口与日志位置、底盘 firmware ideal/physical 参数表与“仅仿真近似、不得用于实车调参”声明、新测试清单与 `full_regression.py` 用法、实测结果（记录本次真实输出）与已知限制/坑（新增：相机光学 frame、depth 16UC1、pty symlink、driver 死区 + 固件死区两档对照、probe 只读、本机无 mosquitto/paho 等）；注明 `explore_node` 本阶段未纳入自动验收（仅复用真实 launch 参数可选开启）。

- [ ] **Step 4: 全量回归**

`bash -lc 'cd /home/yuhao9/cerberus && source /opt/ros/humble/setup.bash && source build/native/install/setup.bash && source build/sim/install/setup.bash && ROS_DOMAIN_ID=0 /usr/bin/python3 sim/scripts/full_regression.py --skip-nav'`（先跑除外 nav 的全部；nav 单独跑避免超时）→ 全部 PASS；再单独跑 `sim_nav_test.py` → PASS；确认 cleanup 后无残留进程（`pgrep -fa 'gzserver|ros2 launch cerberus_sim|sim_|mock_|mini_|chassis_driver|monitor_node|remote_bridge|cloud_gateway|ros_probe|mjpeg_relay'`）。

- [ ] **Step 5: 提交**

```bash
git add -- sim/scripts/full_regression.py sim/launch/full.launch.py sim/README.md
git commit -m "sim: finalize full-chain defaults, regression runner and docs"
```
