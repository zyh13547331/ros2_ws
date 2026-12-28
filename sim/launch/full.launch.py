#!/usr/bin/env python3
"""sim/launch/full.launch.py —— 第二阶段全链路仿真总入口（x86 无头）。

在当前进度下已接：Gazebo/robot、相机桥、SLAM(可选)、Nav2(可选)、任务层(可选)。
其余模块（目标/检测、语音/云端、视频、MQTT、探针、底盘固件+driver）按任务逐步接入。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

ARG_DEFAULTS = [
    ('use_sim_time', 'true'),
    ('world', ''),
    ('gui', 'false'),
    ('z', '0.02'),
    ('use_slam', 'true'),
    ('use_nav', 'true'),
    ('use_task', 'true'),
    ('task_mode', 'idle'),
    ('task_params', ''),
    ('follow_force_nav2', 'false'),
    ('use_vision', 'false'),
    ('use_person', 'false'),
    ('person_x', '1.5'),
    ('person_y', '0.0'),
    ('person_ghost', 'false'),
    ('use_voice_sim', 'false'),
    ('use_cloud', 'false'),
    ('use_mock_cloud', 'false'),
    ('use_video', 'false'),
    ('use_monitor', 'false'),
    ('use_mqtt_broker', 'false'),
    ('use_probe', 'false'),
    ('use_chassis_driver', 'false'),
    ('firmware_model', 'ideal'),
    ('driver_compensation', ''),
    ('firmware_stall', ''),
]


def _b(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in ('true', '1', 'yes')


def _s(context, name):
    return LaunchConfiguration(name).perform(context)


def _launch(context):
    try:
        share = get_package_share_directory('cerberus_sim')
    except Exception:
        share = SIM_ROOT

    use_sim_time = _s(context, 'use_sim_time')
    sim_time_flag = _b(context, 'use_sim_time')
    world = _s(context, 'world') or os.path.join(share, 'world', 'cerberus_sim_room.world')
    gui = _s(context, 'gui')
    z = _s(context, 'z')
    use_slam = _b(context, 'use_slam')
    use_nav = _b(context, 'use_nav')
    use_task = _b(context, 'use_task')
    task_mode = _s(context, 'task_mode')
    task_params = _s(context, 'task_params')
    follow_force_nav2 = _s(context, 'follow_force_nav2')
    use_chassis_driver = _b(context, 'use_chassis_driver')
    use_vision = _b(context, 'use_vision')
    use_person = _b(context, 'use_person')
    person_x = _s(context, 'person_x')
    person_y = _s(context, 'person_y')
    person_ghost = _b(context, 'person_ghost')

    gt_odom_topic = '/ground_truth/odom' if use_chassis_driver else '/odom'

    if use_chassis_driver:
        odom_topic = '/ground_truth/odom'
        use_odom_tf = 'false'
        enable_imu = 'false'
        cmd_vel_topic = 'cmd_vel_sim'
    else:
        odom_topic = '/odom'
        use_odom_tf = 'true'
        enable_imu = 'true'
        cmd_vel_topic = 'cmd_vel_mux' if use_task else 'cmd_vel'

    actions = []
    actions.append(LogInfo(msg=(
        f'[full] slam={use_slam} nav={use_nav} task={use_task}({task_mode}) '
        f'chassis_driver={use_chassis_driver} odom_topic={odom_topic} '
        f'cmd_vel_topic={cmd_vel_topic}')))

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
        launch_arguments={
            'world': world,
            'gui': gui,
            'z': z,
            'use_sim_time': use_sim_time,
            'odom_topic': odom_topic,
            'cmd_vel_topic': cmd_vel_topic,
            'enable_imu': enable_imu,
            'use_odom_tf': use_odom_tf,
        }.items(),
    )
    actions.append(robot)

    camera_bridge = Node(
        package='cerberus_sim', executable='sim_camera_bridge', name='sim_camera_bridge',
        parameters=[{'use_sim_time': sim_time_flag}], output='screen',
    )
    actions.append(TimerAction(period=1.0, actions=[camera_bridge]))

    if use_person:
        model_dir = 'person_ghost' if person_ghost else 'person_sim'
        sdf_path = os.path.join(share, 'models', model_dir, 'model.sdf')
        spawn_person = Node(
            package='gazebo_ros', executable='spawn_entity.py',
            name='spawn_person_sim',
            arguments=['-entity', 'person_sim', '-file', sdf_path,
                       '-x', person_x, '-y', person_y, '-z', '0.8'],
            output='screen',
        )
        target_driver = Node(
            package='cerberus_sim', executable='sim_target_driver', name='sim_target_driver',
            parameters=[{'use_sim_time': sim_time_flag}],
            output='screen',
        )
        actions.append(TimerAction(period=3.0, actions=[spawn_person, target_driver]))

    if use_vision:
        detector = Node(
            package='cerberus_sim', executable='sim_detector', name='sim_detector',
            parameters=[{'use_sim_time': sim_time_flag,
                         'ground_truth_odom_topic': gt_odom_topic}],
            output='screen',
        )
        tracker = Node(
            package='cerberus_sim_vision_ext', executable='byte_tracker_node', name='byte_tracker',
            parameters=[{'use_sim_time': sim_time_flag}],
            output='screen',
        )
        semantic = Node(
            package='cerberus_sim_vision_ext', executable='semantic_projection_node',
            name='semantic_projection',
            parameters=[{'use_sim_time': sim_time_flag}],
            output='screen',
        )
        actions.append(TimerAction(period=2.0, actions=[detector]))
        actions.append(TimerAction(period=3.0, actions=[tracker, semantic]))

    if use_task:
        if not task_params:
            task_params = os.path.join(
                get_package_share_directory('cerberus_task_cpp'),
                'config', 'task_params.yaml')
        task_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('cerberus_task_cpp'), 'launch', 'task.launch.py')),
            launch_arguments={
                'mode': task_mode,
                'task_params': task_params,
                'follow_force_nav2': follow_force_nav2,
            }.items(),
        )
        actions.append(TimerAction(period=1.0, actions=[task_launch]))

    if use_slam:
        slam = Node(
            package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
            parameters=[os.path.join(
                get_package_share_directory('cerberus_mapping'),
                'config', 'slam_params.yaml'),
                {'use_sim_time': sim_time_flag, 'transform_publish_period': 0.05}],
            output='screen',
        )
        actions.append(TimerAction(period=8.0, actions=[slam]))

    if use_nav:
        navigation = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('cerberus_navigation'),
                'launch', 'navigation.launch.py')),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        )
        actions.append(TimerAction(period=12.0, actions=[navigation]))

    return actions


def generate_launch_description():
    declarations = []
    for name, default in ARG_DEFAULTS:
        declarations.append(DeclareLaunchArgument(name, default_value=default))
    return LaunchDescription(declarations + [OpaqueFunction(function=_launch)])
