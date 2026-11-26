# cerberus_chassis_cpp

底盘驱动的 C++ 实现，1:1 移植自 `cerberus_chassis`（Python）。存在的唯一理由是
CPU：Python 版每条消息都要序列化 + DDS 拷贝，上行 100Hz 时底盘进程独占整机
29% CPU（3 核板子 load 20+，EKF/Nav2 因此丢帧）。

## 实测（同机、同一 pty 假底盘、odom/imu 各 50Hz）

| 实现 | 单核 CPU |
| --- | --- |
| `cerberus_chassis`（Python） | 50 ~ 59 % |
| `cerberus_chassis_cpp` | 3.6 ~ 5.4 % |

复测：`python3 -u TOOLS/chassis_cpu_bench.py`（见下）。

## 对外契约不变

节点名 `chassis_driver`，话题/服务/参数名与 Python 版完全一致，所以 launch、参数
文件、下游节点都不用改：

- 订阅 `cmd_vel`
- 发布 `odom`、`imu`、`gps/fix`、`ultrasonic/{left,center,right}`、
  `battery_state`、`diagnostics`、TF `odom -> base_footprint`
- 服务 `chassis/estop` (SetBool)、`chassis/clear_fault` (Trigger)
- 参数：`port baud track_mm cmd_timeout wheel_deadband_mmps
  wheel_deadband_floor_mmps seq_file publish_tf imu_invert_yaw
  odom_rate imu_rate gps_rate ultrasonic_rate battery_rate`

注意 `track_mm` 在 params.yaml 里是整数，本包按 `int64` 声明（与 Python 版一致）；
写成 `double` 会因参数类型不匹配直接启动失败。

## 如何切换

```bash
# 单跑底盘
ros2 launch cerberus_chassis chassis_driver.launch.py impl:=cpp

# 整机
ros2 launch cerberus_bringup bringup.launch.py chassis_impl:=cpp
```

默认仍是 `python`。C++ 版已在 pty 假底盘上验证过上行解析、发布频率、下行序号、
使能位、急停锁存、watchdog，但**还没上实车**；实车验证通过后再把两个 launch 的
默认值改成 `cpp`，并把 Python 版移到 `scripts/_archive`（与 vision 包的做法一致）。

## 离线自检（不需要底盘硬件）

`TOOLS/chassis_cpp_e2e.py` 用 pty 假装固件：按 104Hz 灌上行帧，检查
odom/imu/超声/电池频率、里程计前进、下行序号连续性、使能位、急停锁存与 watchdog。

```bash
bash -c 'source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash \
         && cd ~/ros2_ws && python3 -u TOOLS/chassis_cpp_e2e.py'
```

## 移植时踩到的两个坑（已修）

1. 串口 `open()` 用了 `O_NONBLOCK` 且没清掉：`read()` 立刻返回 `EAGAIN`，
   `VTIME` 不生效，接收线程变成忙等，白烧一个核。
2. `rclpy.spin_once(timeout_sec=...)` 在 Humble + Fast DDS 上会退化忙等
   （`TOOLS/web/ros_probe.py` 就踩了，常年 13.5% CPU）。C++ 版用阻塞
   `rclcpp::spin()`，没有这个问题。
