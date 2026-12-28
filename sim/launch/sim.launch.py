#!/usr/bin/env python3
"""sim/launch/sim.launch.py —— Cerberus Gazebo 仿真整机启动入口（x86 本机）

内容：robot.launch.py（Gazebo + spawn + TF）→ slam_toolbox（可选）→ Nav2。

只拉起仿真世界 + 机器人 + TF + 导航/建图链；**不**拉实机专用节点
（底盘串口、雷达串口、Astra USB、BPU 视觉、语音、MQTT/云端、探针）。

依赖（/opt/ros/humble 均已装好）：Gazebo Classic 11、gazebo_ros、
gazebo_plugins、nav2_bringup、slam_toolbox、robot_state_publisher、xacro。

参数：
  world      场地 .world，默认 sim/world/cerberus_sim_apartment.world
             （旧空场地可用 world:=.../cerberus_sim_room.world 选回）
  gui        true 开 gzclient（吃内存，默认 false 无头）
  use_slam   true 起 slam_toolbox（建图；默认 false 只跑 Nav2）
  use_nav    true 起 Nav2（默认 true）
  rviz       true 同时起 rviz2 显示建图（默认 false）
  z          机器人 spawn 高度 m（默认 0.02）

用法：
  source /home/yuhao9/cerberus/build/native/install/setup.bash
  ros2 launch cerberus_sim sim.launch.py
  ros2 launch cerberus_sim sim.launch.py gui:=true use_slam:=true use_nav:=false rviz:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def generate_launch_description():
    # 优先从安装后的 share/cerberus_sim 取；没安装就直接用仓库 sim/。
    try:
        SHARE = get_package_share_directory('cerberus_sim')
    except Exception:
        SHARE = SIM_ROOT
    world_default = os.path.join(SHARE, 'world', 'cerberus_sim_apartment.world')
    robot_launch = os.path.join(SHARE, 'launch', 'robot.launch.py')

    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    use_slam = LaunchConfiguration('use_slam')
    use_nav = LaunchConfiguration('use_nav')
    rviz = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    z = LaunchConfiguration('z')

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(robot_launch),
        launch_arguments={
            'world': world,
            'gui': gui,
            'z': z,
            'use_sim_time': use_sim_time,
        }.items(),
    )

    slam = Node(
        package='slam_toolbox', executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[os.path.join(
            get_package_share_directory('cerberus_mapping'),
            'config', 'slam_params.yaml'),
            {'use_sim_time': use_sim_time, 'transform_publish_period': 0.05}],
        output='screen',
        condition=IfCondition(use_slam),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(
            get_package_share_directory('cerberus_mapping'),
            'rviz', 'mapping.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(rviz),
    )

    # Nav2：复用 cerberus_navigation 的 navigation.launch.py。
    # 它默认读 nav2_params.yaml；这里只传 use_sim_time。
    # 本机没装 robot_localization：odom→base_footprint 由 gazebo_ros_p3d
    # （真实位姿）/odom_tf 发，map→odom 由 slam_toolbox 发（use_slam:=true 时）。
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('cerberus_navigation'),
            'launch', 'navigation.launch.py')),
        condition=IfCondition(use_nav),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('world', default_value=world_default),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('use_slam', default_value='false'),
        DeclareLaunchArgument('use_nav', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('z', default_value='0.02'),
        LogInfo(msg='[sim] cerberus sim: robot + slam(optional) + nav2(optional) + rviz(optional)'),
        robot,
        TimerAction(period=8.0, actions=[slam]),
        TimerAction(period=12.0, actions=[navigation]),
        TimerAction(period=6.0, actions=[rviz_node]),
    ])
