#!/usr/bin/env python3
"""sim/launch/robot.launch.py —— 只起「Gazebo + 机器人 + TF」，不起导航

用途：先验证仿真本身（车能不能 spawn、TF 是否齐、/scan /odom /imu 有没有数据）。
sim.launch.py 会包含这个文件；单独跑它可省去 Nav2 的 CPU/内存。

用法：
  source /home/yuhao9/cerberus/build/native/install/setup.bash
  source build/sim/install/setup.bash
  ros2 launch cerberus_sim robot.launch.py [world:=...] [gui:=true]
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def generate_launch_description():
    try:
        share = get_package_share_directory('cerberus_sim')
    except Exception:
        share = SIM_ROOT
    world_default = os.path.join(share, 'world', 'cerberus_sim_apartment.world')
    sim_xacro = os.path.join(share, 'urdf', 'cerberus_sim.xacro')

    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    z = LaunchConfiguration('z')
    use_sim_time = LaunchConfiguration('use_sim_time')
    odom_topic = LaunchConfiguration('odom_topic')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    enable_imu = LaunchConfiguration('enable_imu')
    use_odom_tf = LaunchConfiguration('use_odom_tf')

    robot_description = ParameterValue(
        Command(['xacro ', sim_xacro,
                 ' odom_topic:=', odom_topic,
                 ' cmd_vel_topic:=', cmd_vel_topic,
                 ' enable_imu:=', enable_imu]), value_type=str)

    gzserver = ExecuteProcess(
        # gazebo_ros_state 是 WorldPlugin，只能写在 world SDF 里（-s 只加载 SystemPlugin）
        cmd=['gzserver', '-s', 'libgazebo_ros_init.so',
             '-s', 'libgazebo_ros_factory.so', world],
        output='screen',
    )
    gzclient = ExecuteProcess(
        cmd=['gzclient'], output='screen', condition=IfCondition(gui))

    spawn = Node(
        package='gazebo_ros', executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'cerberus',
                   '-x', '0', '-y', '0', '-z', z],
        output='screen',
    )

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': use_sim_time}],
        output='screen',
    )

    # 本机 diff_drive 自带 odom 不可信（见 urdf/cerberus_sim_plugins.xacro）；
    # /odom 由 p3d 插件按真实位姿发，p3d 不发 TF，这里补 odom->base_footprint。
    odom_tf = Node(
        package='cerberus_sim', executable='odom_tf',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(use_odom_tf),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('world', default_value=world_default),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('z', default_value='0.02'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='cmd_vel'),
        DeclareLaunchArgument('enable_imu', default_value='true'),
        DeclareLaunchArgument('use_odom_tf', default_value='true'),
        LogInfo(msg=['[sim] robot only, world = ', world]),
        gzserver, gzclient,
        TimerAction(period=2.0, actions=[rsp, spawn]),
        TimerAction(period=6.0, actions=[odom_tf]),
    ])
