# cerberus_monitor

Cerberus 小车的**远程监控桥**：把 ROS 侧遥测上行到 MQTT，把云端命令下行回 ROS。
不含业务逻辑，只做搬运与字段映射；broker 不可达时节点照常运行并自动重连。

## 数据流

| 方向 | ROS 话题 | MQTT 主题 | 说明 |
|---|---|---|---|
| 上行 | `task_status`（`cerberus_msgs/TaskStatus`） | `cerberus/<device_id>/task_status` | 任务状态变化时即发 |
| 上行 | `odom`（`nav_msgs/Odometry`） | `cerberus/<device_id>/position` | 按 `position_interval` 周期采样最近一帧 |
| 下行 | `task_command`（`cerberus_msgs/TaskCommand`） | `cerberus/<device_id>/command` | 收到 JSON 报文即发布 |

上行报文均为 JSON（UTF-8，非 ASCII 不转义）。

## 运行

```bash
ros2 launch cerberus_monitor monitor.launch.py
ros2 launch cerberus_monitor monitor.launch.py broker_host:=192.168.1.10 device_id:=cerberus_02
```

## 参数

默认值全部来自 `config/monitor_params.yaml`（改 yaml 即生效，`--symlink-install`
下无需重编译），同名 launch 参数可逐项覆盖：

| 参数 | 默认 | 说明 |
|---|---|---|
| `broker_host` | `10.50.240.172` | MQTT broker 地址 |
| `broker_port` | `1883` | broker 端口 |
| `keepalive` | `60` | MQTT 心跳 s |
| `qos` | `1` | 发布/订阅 QoS |
| `username` / `password` | 空 | broker 认证，空 = 匿名 |
| `device_id` | `cerberus_01` | 设备标识，决定主题前缀 |
| `mqtt_client_id` | 空 | MQTT client id，空则用 `device_id`；同 broker 多机必须唯一 |
| `mqtt_topic_prefix` | `cerberus` | 主题前缀 |
| `position_interval` | `2.0` | 位姿上报周期 s，<=0 关闭 |
| `task_status_topic` | `task_status` | 订阅：任务状态 |
| `odom_topic` | `odom` | 订阅：里程计 |
| `task_command_topic` | `task_command` | 发布：任务命令 |

## 断网行为

节点不因 broker 不可达而退出：MQTT 采用非阻塞连接 + 1~30s 指数退避自动重连，
重连后自动恢复订阅。断线期间上行按 QoS 语义处理（QoS 0 丢弃、QoS>0 缓存待重连发送）。

## 依赖

`python3-paho-mqtt`（Ubuntu 22.04 上是 paho-mqtt 2.x，代码同时兼容 1.x）。

## 与整机的接入

本包是**自包含**的：自己的 launch 只起 `monitor_node`，不 include 其他包。
若要在整机启动时一并拉起，需在 `cerberus_bringup` 里 include 本包的 launch
（按项目约定，包间联动只允许出现在 bringup 包）。
