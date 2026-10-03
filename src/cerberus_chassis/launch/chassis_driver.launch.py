#!/usr/bin/env python3
# 底盘驱动启动文件：加载 config/params.yaml，并允许命令行覆盖单项参数
#
# 用法：
#   ros2 launch cerberus_chassis chassis_driver.launch.py
#   ros2 launch cerberus_chassis chassis_driver.launch.py port:=/dev/ttyAMA2 track_mm:=120
#   ros2 launch cerberus_chassis chassis_driver.launch.py params_file:=/path/to/my.yaml
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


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
        # 40pin 脚 7/29 = UART7。ttyAMA0 是内核 console 已弃用；ttyAMA1 未引到排针；
        # ttyS0~ttyS3 是 serial8250 占位节点，打不开
        DeclareLaunchArgument(
            'port', default_value='/dev/ttyAMA2',
            description='底盘串口(40pin 脚7/29 = /dev/ttyAMA2；/dev/ttyUSB0 是雷达的口，别写错)'),
        DeclareLaunchArgument(
            'baud', default_value='115200',
            description='串口波特率'),
        DeclareLaunchArgument(
            'track_mm', default_value='113',
            description='轮距 mm（标定值）'),
        DeclareLaunchArgument(
            'cmd_timeout', default_value='0.5',
            description='cmd_vel 看门狗超时 s，0=关闭'),
    ]

    chassis_node = Node(
        package='cerberus_chassis',
        # 可执行文件名/节点名是 chassis_driver，不要写成包名 cerberus_chassis
        executable='chassis_driver',
        name='chassis_driver',
        output='screen',
        # 先加载参数文件，再用 launch 参数覆盖，命令行优先级最高
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'port': LaunchConfiguration('port'),
                'baud': LaunchConfiguration('baud'),
                'track_mm': LaunchConfiguration('track_mm'),
                'cmd_timeout': LaunchConfiguration('cmd_timeout'),
            },
        ],
    )

    return LaunchDescription(declare_args + [chassis_node])
