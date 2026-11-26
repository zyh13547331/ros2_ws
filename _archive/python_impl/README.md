# Python 实现归档（不再编译、不再使用，但保留）

这里的文件已被对应的 C++ 实现取代，**不参与 `colcon build`，也不会被
launch 或 systemd 启动**。保留它们只为两件事：

1. 出问题时能对照「原来的 Python 是怎么写的」；
2. 需要回退时不用翻 git 历史。

## 归档清单与替换关系

| 归档文件 | 取代它的 C++ 实现 | 验证方式 |
|---|---|---|
| `cerberus_task/follow_person.py` | `cerberus_follow_cpp/follow_person` | `TOOLS/follow_ab.py` 合成输入 A/B：35 项状态迁移逐项一致、峰值逐位一致、末帧文案逐字一致 |
| `cerberus_chassis/chassis_driver.py` | `cerberus_chassis_cpp/chassis_driver` | `TOOLS/chassis_cpp_e2e.py` 假底盘 e2e 17/17 PASS |
| `cerberus_monitor/ros_probe.py` | `cerberus_probe_cpp/ros_probe_cpp` | `/status`、`/system` 逐字段比对：节点清单 42/42、topic 110、service 350 全等 |
| `cerberus_monitor/monitor_node.py` | `cerberus_monitor_cpp/monitor_node` | 整机栈 `monitor_impl:=cpp` 运行 |
| `cerberus_monitor/remote_bridge.py` | `cerberus_monitor_cpp/remote_bridge` | 整机栈 `monitor_impl:=cpp` 运行 |

## 仍在使用的 Python（**没有**归档）

| 文件 | 为什么还在 |
|---|---|
| `cerberus_task/mode_manager.py` | 唯一允许写底盘速度的仲裁器，尚无 C++ 版 |
| `cerberus_chassis/x5_protocol.py` | 协议定义；`TOOLS/chassis_cpp_e2e.py`、`chassis_cpu_bench.py` 直接 `import` 它来构造/校验帧 |
| `cerberus_monitor/panel.py` | 网页控制台，systemd `cerberus-panel.service` 直接跑它 |
| `cerberus_monitor/cam_server.py` | MJPEG 视频服务，无 C++ 版 |

## CPU 收益（RDK X5 实测）

| 节点 | Python | C++ |
|---|---|---|
| `follow_person` | 52.7% | **10.9%** |
| `ros_probe` | 56.7% | **~9%** |
| `chassis_driver` | ~24% | **~8%** |
| `monitor_node` | 22.7% | **2.9%** |
| `remote_bridge` | 58% | **7.9%** |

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