# Python 实现归档（不再编译、不再使用，但保留）

这里的文件已被对应的 C++ 实现取代，**不参与 `colcon build`，也不会被
launch 或 systemd 启动**。保留它们只为两件事：

1. 出问题时能对照「原来的 Python 是怎么写的」；
2. 需要回退时不用翻 git 历史。

## 归档清单与替换关系

### 节点级实现（整个节点的 Python 版）

| 归档文件 | 取代它的 C++ 实现 |
|---|---|
| `cerberus_task/follow_person.py` | `cerberus_follow_cpp/follow_person` |
| `cerberus_chassis/chassis_driver.py` | `cerberus_chassis_cpp/chassis_driver` |
| `cerberus_monitor/ros_probe.py` | `cerberus_probe_cpp/ros_probe_cpp` |
| `cerberus_monitor/monitor_node.py` | `cerberus_monitor_cpp/monitor_node` |
| `cerberus_monitor/remote_bridge.py` | `cerberus_monitor_cpp/remote_bridge` |
| `cerberus_task/mode_manager.py` | `cerberus_task_cpp/mode_manager` | `TOOLS/mode_ab.py` 21 项逐项一致；空转 CPU 8.05% -> 1.55% |
| `cerberus_vision/byte_tracker_node.py` | `cerberus_vision/byte_tracker_node`（同包内 C++ 版） | 与 supervision 0.22.0 逐帧 track_id 对拍 60/60 一致；10Hz 三目标 CPU 23.40% -> 1.20% |
| `cerberus_cloud/cloud_gateway_node.py`（含整包骨架） | `cerberus_cloud_cpp/cloud_gateway_node` | 窗口/兜底/网页播报 10 项逐项一致 |

### 随之失效的辅助模块（只被上面那些文件引用过）

| 归档文件 | 原本的引用方 |
|---|---|
| `cerberus_chassis/down_seq.py` | 只被 `chassis_driver.py` 引用 |
| `cerberus_chassis/serial_link.py` | 同上 |
| `cerberus_chassis/odom_integrator.py` | 同上 |
| `cerberus_chassis/publishers.py` | 同上 |
| `cerberus_chassis/safety.py` | 同上 |
| `cerberus_chassis/velocity_intent.py` | 同上 |
| `cerberus_chassis/seq_recovery.py` | 同上 |
| `cerberus_chassis/diagnostics.py` | 同上 |
| `cerberus_monitor/mqtt_client.py` | 只被 `monitor_node.py` / `remote_bridge.py` 引用 |

### 旧的替换关系表（保留供对照）

| 归档文件 | 取代它的 C++ 实现 | 验证方式 |
|---|---|---|
| `cerberus_task/follow_person.py` | `cerberus_follow_cpp/follow_person` | `TOOLS/follow_ab.py` 合成输入 A/B：35 项状态迁移逐项一致、峰值逐位一致、末帧文案逐字一致 |
| `cerberus_chassis/chassis_driver.py` | `cerberus_chassis_cpp/chassis_driver` | `TOOLS/chassis_cpp_e2e.py` 假底盘 e2e 17/17 PASS |
| `cerberus_monitor/ros_probe.py` | `cerberus_probe_cpp/ros_probe_cpp` | `/status`、`/system` 逐字段比对：节点清单 42/42、topic 110、service 350 全等 |
| `cerberus_monitor/monitor_node.py` | `cerberus_monitor_cpp/monitor_node` | 整机栈 `monitor_impl:=cpp` 运行 |
| `cerberus_monitor/remote_bridge.py` | `cerberus_monitor_cpp/remote_bridge` |
| `cerberus_task/mode_manager.py` | `cerberus_task_cpp/mode_manager` | `TOOLS/mode_ab.py` 21 项逐项一致；空转 CPU 8.05% -> 1.55% |
| `cerberus_vision/byte_tracker_node.py` | `cerberus_vision/byte_tracker_node`（同包内 C++ 版） | 与 supervision 0.22.0 逐帧 track_id 对拍 60/60 一致；10Hz 三目标 CPU 23.40% -> 1.20% |
| `cerberus_cloud/cloud_gateway_node.py`（含整包骨架） | `cerberus_cloud_cpp/cloud_gateway_node` | 窗口/兜底/网页播报 10 项逐项一致 | 整机栈 `monitor_impl:=cpp` 运行 |

## 独立工具（移到 `TOOLS/`，不参与工程但在用）

| 新位置 | 说明 |
|---|---|
| `TOOLS/x5_protocol.py` | 底盘串口协议常量与编解码。**只是测试工具需要**（`TOOLS/chassis_cpp_e2e.py`、`chassis_cpu_bench.py` 用它构帧/校验），不属于节点实现。两个脚本已改成从同目录 `import`，不再依赖 `cerberus_chassis` 包。 |
| `TOOLS/web/panel.py` | 网页控制台（HTTP + MQTT）。systemd `cerberus-panel.service` 按路径直跑，不是 ROS 节点，1146 行纯 HTTP 改 C++ 零收益。 |
| `TOOLS/web/cam_server.py` | MJPEG 视频服务。同上，按路径跑。 |

## 仍在 `src/` 下的 Python（只剩骨架，不再是节点）

以下包已**没有任何 Python 节点实现**，`console_scripts` 全部清空，
只保留 launch / 参数 / setup.py 元数据（ament_python 需要它们）：

| 包 | 保留原因 |
|---|---|
| `cerberus_task` | 承载 `launch/task.launch.py` 与 `config/task_params.yaml` |
| `cerberus_monitor` | 承载 `launch/` 与 `config/monitor_params.yaml` |
| `cerberus_navigation` | 承载 `launch/` 与 EKF/Nav2 参数 |
| `cerberus_chassis` | 承载 `launch/chassis_driver.launch.py` 与 `config/params.yaml` |

用 `grep -rn "console_scripts" -A3 src/*/setup.py` 可确认这些列表里已无可执行入口。

### 按你的要求保留未动的运维脚本

`TOOLS/start_stack.sh`、`stop_stack.sh`、`reset_stack.sh`、`sensor_check.sh`、
`record_run.sh`，以及 `TOOLS/web/` 下全部 4G / 相机 / 网页脚本。
它们「没人 import」是因为已被 systemd 接管，但手工排障时仍在用。

### 已删除的失效软链

`TOOLS/web/ros_probe.py` 原本软链到 `src/cerberus_monitor/cerberus_monitor/ros_probe.py`，
该目标归档后成了断链，已删除（探针现在由 `cerberus-probe.service` 直接跑
`ros_probe_cpp`）。

## CPU 收益（RDK X5 实测）

| 节点 | Python | C++ |
|---|---|---|
| `follow_person` | 52.7% | **10.9%** |
| `ros_probe` | 56.7% | **~9%** |
| `chassis_driver` | ~24% | **~8%** |
| `monitor_node` | 22.7% | **2.9%** |
| `remote_bridge` | 58% | **7.9%** |
| `mode_manager` | 8.05% | **1.55%** |
| `byte_tracker` | 23.40%（10Hz 三目标） | **1.20%** |
| `cloud_gateway` | 0.5% | ~0.5%（业务本来就轻，改 C++ 主要是去掉解释器常驻） |
| `set_initial_pose`（一次性工具） | 起一个解释器 | 起一个 20ms 的进程 |

## 回退方式

```bash
# 跟随节点
cp _archive/python_impl/cerberus_task/follow_person.py \
   src/cerberus_task/cerberus_task/
# 再在 src/cerberus_task/setup.py 的 console_scripts 里加回
#   'follow_person = cerberus_task.follow_person:main',
colcon build --packages-select cerberus_task
# 启动时用 follow_impl:=python
```

底盘/监控同理，各自把文件拷回原位、在 setup.py 加回入口、
用 `impl:=python` / `monitor_impl:=python` 启动。

仲裁器与云端网关有对应的 launch 开关，不用改代码：

```bash
# 仲裁器回退 Python（cerberus_task 包，需先把 mode_manager.py 拷回）
cp _archive/python_impl/cerberus_task/mode_manager.py src/cerberus_task/cerberus_task/
# 再在 src/cerberus_task/setup.py 的 console_scripts 里加回
#   'mode_manager = cerberus_task.mode_manager:main',
colcon build --packages-select cerberus_task
ros2 launch cerberus_bringup system.launch.py mode_impl:=python
```

云端网关没有 `cloud_impl` 开关（整个 Python 包已撤出 `src/`）：
把 `_archive/python_impl/cerberus_cloud/` 整个拷回 `src/cerberus_cloud/`，
再把 `system.launch.py` 里 `package='cerberus_cloud_cpp'` 改回 `'cerberus_cloud'`。