#!/usr/bin/env python3
# 底盘驱动启动文件：加载 config/params.yaml，并允许命令行覆盖单项参数
#
# 用法：
#   ros2 launch cerberus_chassis_cpp chassis_driver.launch.py
#   ros2 launch cerberus_chassis_cpp chassis_driver.launch.py port:=/dev/cerberus_chassis track_mm:=324
#   ros2 launch cerberus_chassis_cpp chassis_driver.launch.py params_file:=/path/to/my.yaml
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    # 默认参数文件：install 后位于 share/cerberus_chassis/config/params.yaml
    default_params_file = os.path.join(
        get_package_share_directory('cerberus_chassis_cpp'), 'config', 'params.yaml')

    # 以下参数均可用命令行覆盖。rclpy 会按节点声明时的类型转换字符串，
    # 所以 default_value 写成字符串是安全的
    declare_args = [
        DeclareLaunchArgument(
            'params_file', default_value=default_params_file,
            description='底盘参数文件路径'),
        # RDK X5 的 40pin UART1 是 Pin 8(TX)/Pin 10(RX)，对应 /dev/ttyS1。
        # /dev/ttyS0 是系统调试口，不要用于底盘通信。
        DeclareLaunchArgument(
            'port', default_value='/dev/cerberus_chassis',
            description='底盘串口（udev 软链 /dev/cerberus_chassis → /dev/ttyS1；'
                        '没装规则时可传 /dev/ttyS1；/dev/ttyUSB0 是雷达的口，别写错）'),
        DeclareLaunchArgument(
            'baud', default_value='115200',
            description='串口波特率'),
        DeclareLaunchArgument(
            'track_mm', default_value='324',
            description='轮距 mm（car_v3 左右履带/齿盘中心距）'),
        DeclareLaunchArgument(
            'cmd_timeout', default_value='0.5',
            description='cmd_vel 看门狗超时 s，0=关闭'),
        DeclareLaunchArgument(
            'lidar_watchdog_enabled', default_value='false',
            description='是否在 /scan 失流时锁存底盘急停；整机 launch 按 use_lidar 设置'),
        DeclareLaunchArgument(
            'lidar_scan_topic', default_value='/scan',
            description='雷达 LaserScan 话题'),
        DeclareLaunchArgument(
            'lidar_scan_timeout', default_value='3.0',
            description='/scan 最后一帧后的停车阈值 s'),
        DeclareLaunchArgument(
            'lidar_startup_grace', default_value='25.0',
            description='首次 /scan 到达前的启动宽限期 s；必须覆盖雷达自身'
                        '启动耗时（实测 4.6s）+ 分步延迟，7s 会误杀'),
        DeclareLaunchArgument(
            'wheel_dither_enabled', default_value='true',
            description='死区抖振：低于 110mm/s 的轮速改成满幅/0 交替，'
                        '提高转角分辨率（目标在侧方/后方时不会画大弧）。'
                        '生产整机默认启用；单独调试底盘可传 false 关闭'),
        # 生产默认 false：由 EKF 唯一发布 odom->base_footprint；
        # 不用 EKF 时必须显式传 publish_tf:=true（否则没有 odom->base_footprint）。
        # 禁止与 params.yaml / 节点默认值不一致（CT-9）。
        DeclareLaunchArgument(
            'publish_tf', default_value='false',
            description='是否发布 odom->base_footprint（默认 false，由 EKF 发布；不用 EKF 时传 true）'),
        DeclareLaunchArgument(
            'imu_invert_yaw', default_value='true',
            description='固件 IMU 的 yaw 方向与 ROS 相反，默认取反'),
        # 速度指令输入话题。默认 cmd_vel（单独跑底盘/跑 Nav2 时就是这样）。
        # 启用多功能任务层（mode_manager）时要改成 cmd_vel_mux：
        # 那时 cmd_vel 由各模式自己占用，底盘只接受仲裁后的 cmd_vel_mux。
        # bringup.launch.py 的 use_task:=true 会自动传这个值。
        DeclareLaunchArgument(
            'cmd_vel_topic', default_value='cmd_vel',
            description='底盘订阅的速度话题。用 mode_manager 时传 cmd_vel_mux'),
    ]

    # Python 实现已整个撤出 src（归档在 _archive/python_impl/cerberus_chassis/），
    # 这里不再需要 impl 分支：本包就是唯一实现。
    chassis_node = Node(
        package='cerberus_chassis_cpp',
        # 可执行文件名/节点名是 chassis_driver，不要写成包名 cerberus_chassis
        executable='chassis_driver',
        name='chassis_driver',
        output='screen',
        # 【自愈】底盘驱动是单点：进程一死车就彻底不能动，必须自动拉起。
        # 掉线窗口期不会有失控风险 —— 底盘固件侧的 cmd_vel 看门狗
        # (cmd_timeout=0.5s) 会在指令断流后立刻停车，本节点重启后
        # 重新打开串口即可恢复。respawn_delay 给 2s：太快会在
        # 串口还没被内核释放时反复 open 失败。
        respawn=True,
        respawn_delay=2.0,
        # 驱动代码里用的是相对名 'cmd_vel'，这里把它重映射到可配置的话题：
        # 默认仍是 cmd_vel（行为不变），启用任务层时改为 cmd_vel_mux。
        # 注意 remap 的 from 必须写相对名 'cmd_vel'，写绝对名 '/cmd_vel'
        # 匹配不上节点内部的相对名，remap 会静默失效。
        remappings=[('cmd_vel', LaunchConfiguration('cmd_vel_topic'))],
        # 先加载参数文件，再用 launch 参数覆盖，命令行优先级最高
        parameters=[
            LaunchConfiguration('params_file'),
            {
                # rclcpp 的类型检查比 rclpy 严：从 launch 传下来的都是字符串，
                # int / double 参数必须显式定型，否则节点起不来
                # （报 "Wrong parameter type"）。Python 版靠 rclpy 自动转换，
                # 移植时必须补上这一层。
                'port': LaunchConfiguration('port'),
                'baud': ParameterValue(
                    LaunchConfiguration('baud'), value_type=int),
                # track_mm 在节点里声明为 int64，yaml 也是整数；这里必须
                # 用 int，用 float 会被 rclcpp 拒绝（int 参数不允许被 double 覆盖）
                'track_mm': ParameterValue(
                    LaunchConfiguration('track_mm'), value_type=int),
                'cmd_timeout': ParameterValue(
                    LaunchConfiguration('cmd_timeout'), value_type=float),
                'lidar_watchdog_enabled': ParameterValue(
                    LaunchConfiguration('lidar_watchdog_enabled'), value_type=bool),
                'lidar_scan_topic': LaunchConfiguration('lidar_scan_topic'),
                'lidar_scan_timeout': ParameterValue(
                    LaunchConfiguration('lidar_scan_timeout'), value_type=float),
                'lidar_startup_grace': ParameterValue(
                    LaunchConfiguration('lidar_startup_grace'), value_type=float),
                'wheel_dither_enabled': ParameterValue(
                    LaunchConfiguration('wheel_dither_enabled'), value_type=bool),
                'publish_tf': ParameterValue(
                    LaunchConfiguration('publish_tf'), value_type=bool),
                'imu_invert_yaw': ParameterValue(
                    LaunchConfiguration('imu_invert_yaw'), value_type=bool),
            },
        ],
    )

    return LaunchDescription(declare_args + [chassis_node])
