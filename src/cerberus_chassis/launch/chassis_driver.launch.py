#!/usr/bin/env python3
# 底盘驱动启动文件：加载 config/params.yaml，并允许命令行覆盖单项参数
#
# 用法：
#   ros2 launch cerberus_chassis chassis_driver.launch.py
#   ros2 launch cerberus_chassis chassis_driver.launch.py port:=/dev/cerberus_chassis track_mm:=211
#   ros2 launch cerberus_chassis chassis_driver.launch.py params_file:=/path/to/my.yaml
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
        get_package_share_directory('cerberus_chassis'), 'config', 'params.yaml')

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
            'track_mm', default_value='211',
            description='轮距 mm（标定值）'),
        DeclareLaunchArgument(
            'cmd_timeout', default_value='0.5',
            description='cmd_vel 看门狗超时 s，0=关闭'),
        # 启用 EKF 时必须传 publish_tf:=false，否则底盘和 EKF 会同时发布
        # odom->base_footprint，TF 来回覆盖，表现为地图/点云持续抖动
        DeclareLaunchArgument(
            'publish_tf', default_value='false',
            description='是否发布 odom->base_footprint（启用 EKF 时置 false）'),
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
        # 实现选择。python = cerberus_chassis 里的原 Python 驱动；
        # cpp = cerberus_chassis_cpp 里的 C++ 版（话题/服务/参数完全一致）。
        # 实测同一 pty 假底盘、50Hz 发布下 CPU 占用 Python 50.5% vs C++ 3.6%
        # （单核占比），但 C++ 版尚未上实车，默认仍用 python，验证后再改默认值。
        DeclareLaunchArgument(
            # 只支持 cpp。Python 实现已归档到 _archive/python_impl/
            # cerberus_chassis/，入口也从 setup.py 摘掉了。
            # 参数保留是为了让 impl:=python 得到明确提示，而不是
            # 「找不到可执行文件」这种难懂的报错。
            'impl', default_value='cpp',
            description='底盘驱动实现：只支持 cpp。python 版已归档，'
                        '见 _archive/python_impl/cerberus_chassis/'),
    ]

    impl = LaunchConfiguration('impl')
    # 两个包里的可执行名都叫 chassis_driver，节点名也一致，所以下游无需感知
    chassis_node = Node(
        package=PythonExpression([
            "'cerberus_chassis_cpp' if '", impl, "' == 'cpp' "
            "else 'cerberus_chassis_ARCHIVED_USE_CPP'"]),
        # 可执行文件名/节点名是 chassis_driver，不要写成包名 cerberus_chassis
        executable='chassis_driver',
        name='chassis_driver',
        output='screen',
        # 驱动代码里用的是相对名 'cmd_vel'，这里把它重映射到可配置的话题：
        # 默认仍是 cmd_vel（行为不变），启用任务层时改为 cmd_vel_mux。
        # 注意 remap 的 from 必须写相对名 'cmd_vel'，写绝对名 '/cmd_vel'
        # 匹配不上节点内部的相对名，remap 会静默失效。
        remappings=[('cmd_vel', LaunchConfiguration('cmd_vel_topic'))],
        # 先加载参数文件，再用 launch 参数覆盖，命令行优先级最高
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'port': LaunchConfiguration('port'),
                'baud': LaunchConfiguration('baud'),
                'track_mm': LaunchConfiguration('track_mm'),
                'cmd_timeout': LaunchConfiguration('cmd_timeout'),
                'publish_tf': ParameterValue(
                    LaunchConfiguration('publish_tf'), value_type=bool),
                'imu_invert_yaw': ParameterValue(
                    LaunchConfiguration('imu_invert_yaw'), value_type=bool),
            },
        ],
    )

    return LaunchDescription(declare_args + [chassis_node])
