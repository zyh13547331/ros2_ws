# cerberus_description

机器人运动学/几何模型。纯配置包（无节点、无代码），提供 URDF/Xacro 模型、
TF 静态变换和 RViz 显示配置，被 bringup、navigation、rviz 等各处引用。

## 内容

| 路径 | 说明 |
|---|---|
| `urdf/cerberus.urdf.xacro` | 整机模型（car_v3 400×384×172mm）：履带/轮系 + 电子模块 + 相机 + 雷达 + IMU + GPS + 三路超声波 |
| `launch/description.launch.py` | 起 `robot_state_publisher`（+ 可选 `joint_state_publisher`），发布 `robot_description` 与固定 TF |

```bash
ros2 launch cerberus_description description.launch.py
```

## 坐标系

`base_footprint` 是根。关键子帧（名字被其它包硬编码，改动要同步）：

- `base_link` —— 底盘本体（400×210×125，原点在地面；履带/轮系/电子模块挂在下面）
- `odom` → `base_footprint` 由 **EKF**（`cerberus_navigation`）发布，本包不发
- `laser_frame` / `laser_mast_link` —— 雷达，`/scan` 的 frame_id
- `imu_link` —— IMU，`description.launch.py` 发 `base_footprint → imu_link`
  静态 TF；缺了 EKF 会静默丢 IMU
- `camera_link` —— Astra 光心，深度/彩色反投影的基准
- `gps_link`、`ultrasonic_left/center/right_link` —— GPS 与三路超声
  （car_v3：left/right 装在两侧并朝 ±y，center 装在前脸朝 +x；link 的 x 轴即探头朝向）

## 注意

- 履带底盘没有转向关节，左右履带/轮系在实车上也没有 joint_state，URDF 里
  统一用 fixed 只表达几何；差速运动学在底盘驱动里算，不在 URDF 里建模。
- 轮距（左右履带中心距）是标定值 `track_mm`（car_v3 为 324mm），写在底盘
  params.yaml，**不在 URDF 里**——改 URDF 不会改到实际里程计换算。
- 相机/雷达/IMU 的安装偏移如有变化，改 `cerberus.urdf.xacro` 后需重启
  `robot_state_publisher`；TF 树是全栈共享的，改错会让地图/点云错位。
- 本包被 `bringup.launch.py`、`mapping.launch.py`、`description.launch.py`
  多处 include，是启动链的第一环（URDF 要早于依赖 TF 的节点）。
