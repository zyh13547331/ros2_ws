# cerberus_chassis_cpp

底盘驱动的 C++ 实现，1:1 移植自 `cerberus_chassis`（Python）。存在的唯一理由是
CPU：Python 版每条消息都要序列化 + DDS 拷贝，上行 100Hz 时底盘进程独占整机
29% CPU（3 核板子 load 20+，EKF/Nav2 因此丢帧）。

## 实测（同机、同一 pty 假底盘、odom/imu 各 50Hz）

| 实现 | 单核 CPU |
| --- | --- |
| `cerberus_chassis`（Python） | 50 ~ 59 % |
| `cerberus_chassis_cpp` | 3.6 ~ 5.4 % |

复测：`python3 -u TOOLS/bench/chassis_cpu_bench.py`（见下）。

## 对外契约不变

节点名 `chassis_driver`，话题/服务/参数名与 Python 版完全一致，所以 launch、参数
文件、下游节点都不用改：

- 订阅 `cmd_vel`
- 发布 `odom`、`imu`、`gps/fix`、`ultrasonic/{left,center,right}`、
  `battery_state`、`diagnostics`、TF `odom -> base_footprint`
- 服务 `chassis/estop` (SetBool)、`chassis/clear_fault` (Trigger)
- 参数：`port baud track_mm cmd_timeout wheel_deadband_mmps
  wheel_deadband_floor_mmps wheel_dither_enabled
  lidar_watchdog_enabled lidar_scan_topic lidar_scan_timeout lidar_startup_grace
  seq_file publish_tf imu_invert_yaw
  odom_rate imu_rate gps_rate ultrasonic_rate battery_rate`

默认值口径（params.yaml / launch / 节点三处必须一致，见 CT-9）：
`publish_tf` 默认 `false`（由 EKF 唯一发布 `odom->base_footprint`；不用 EKF 时
由 launch 显式传 `true`）；`wheel_dither_enabled` 默认 `true`（生产整机默认启用，
单独调试可传 `false` 关闭）。

整机 launch 会在 `use_lidar:=true` 时启用底盘侧 `/scan` 看门狗：连续 3 秒无有效
LaserScan 即锁存急停；雷达恢复后仍需人工调用 `chassis/estop` 并传 `data:=false`
清除。首次扫描有启动宽限期，按底盘与雷达的启动延迟计算。单独启动底盘时默认关闭，
如同时启动雷达可显式传 `lidar_watchdog_enabled:=true`。

注意 `track_mm` 在 params.yaml 里是整数，本包按 `int64` 声明（与 Python 版一致）；
写成 `double` 会因参数类型不匹配直接启动失败。

## 启动

底盘驱动只有 C++ 一套实现（Python 版已归档到
`_archive/python_impl/cerberus_chassis/`，承载它的 `cerberus_chassis` 包也已整个
撤出 `src/`）。

```bash
# 单跑底盘
ros2 launch cerberus_chassis_cpp chassis_driver.launch.py

# 整机（底盘随 bringup 一起起）
ros2 launch cerberus_bringup_cpp bringup.launch.py
```

已验证：pty 假底盘（`TOOLS/bench/chassis_cpp_e2e.py`）与实车上的上行解析、发布频率、
下行序号、使能位、急停锁存、watchdog 均与 Python 版一致。

## 离线自检（不需要底盘硬件）

`TOOLS/bench/chassis_cpp_e2e.py` 用 pty 假装固件：按 104Hz 灌上行帧，检查
odom/imu/超声/电池频率、里程计前进、下行序号连续性、使能位、急停锁存与 watchdog。

```bash
bash -c 'source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash \
         && cd ~/ros2_ws && python3 -u TOOLS/bench/chassis_cpp_e2e.py'
```

## 移植时踩到的两个坑（已修）

1. 串口 `open()` 用了 `O_NONBLOCK` 且没清掉：`read()` 立刻返回 `EAGAIN`，
   `VTIME` 不生效，接收线程变成忙等，白烧一个核。
2. `rclpy.spin_once(timeout_sec=...)` 在 Humble + Fast DDS 上会退化忙等
   （`TOOLS/web/ros_probe.py` 就踩了，常年 13.5% CPU）。C++ 版用阻塞
   `rclcpp::spin()`，没有这个问题。
