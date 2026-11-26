#!/usr/bin/env python3
# C++ 版监控链路启动文件：monitor_node + remote_bridge（均可独立开关）。
#
# 与 cerberus_monitor/monitor.launch.py 等价，节点名/话题名/参数名完全一致，
# 因此上层（system.launch.py / 网页 / 云端 MQTT）无需任何改动。
# 区别只有一个：参数默认值取自本包 config/monitor_params.yaml，
# 该文件从 cerberus_monitor 包同步而来，内容一致。
#
# 用法：
#   ros2 launch cerberus_monitor_cpp monitor.launch.py
#   ros2 launch cerberus_monitor_cpp monitor.launch.py with_bridge:=false
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_STR_KEYS = (
    'broker_host', 'username', 'password', 'device_id', 'mqtt_client_id',
    'mqtt_topic_prefix', 'task_status_topic', 'odom_topic', 'task_command_topic',
    'mqtt_ca_certs',
)
_BOOL_KEYS = ('mqtt_tls', 'mqtt_tls_insecure')
_INT_KEYS = ('broker_port', 'keepalive', 'qos')
_FLOAT_KEYS = ('position_interval',)


def _load_defaults():
    share_dir = get_package_share_directory('cerberus_monitor_cpp')
    path = os.path.join(share_dir, 'config', 'monitor_params.yaml')
    with open(path, 'r', encoding='utf-8') as handle:
        raw = yaml.safe_load(handle)
    node_defaults = raw['cerberus_monitor']['ros__parameters']
    bridge_defaults = raw.get('remote_bridge', {}).get('ros__parameters', {})
    return path, node_defaults, bridge_defaults


def generate_launch_description():
    default_params, node_defaults, bridge_defaults = _load_defaults()

    declare_args = [
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='参数文件路径，默认为包内 config/monitor_params.yaml'),
        DeclareLaunchArgument(
            'with_bridge', default_value='false',
            description='是否同时启动 remote_bridge（MQTT 命令 -> ROS 业务接口）'),
        DeclareLaunchArgument(
            'teleop_topic', default_value=str(
                bridge_defaults.get('teleop_topic', 'cmd_vel')),
            description='人工控制速度话题（remote_bridge 发布）'),
        DeclareLaunchArgument(
            'teleop_mode', default_value=str(
                bridge_defaults.get('teleop_mode', '')),
            description='人工接管时自动切到的模式；留空表示不切'),
    ]

    # 与 Python 版一致：每个 yaml 键都暴露成同名 launch 参数，
    # 保证「launch 参数名 == 节点参数名」，命令行可逐项覆盖。
    for key in _STR_KEYS:
        declare_args.append(DeclareLaunchArgument(
            key, default_value=str(node_defaults.get(key, '')),
            description='monitor_node 参数 %s' % key))
    for key in _BOOL_KEYS:
        declare_args.append(DeclareLaunchArgument(
            key, default_value=str(node_defaults.get(key, False)).lower(),
            description='monitor_node 参数 %s' % key))
    for key in _INT_KEYS:
        declare_args.append(DeclareLaunchArgument(
            key, default_value=str(node_defaults.get(key, 0)),
            description='monitor_node 参数 %s' % key))
    for key in _FLOAT_KEYS:
        declare_args.append(DeclareLaunchArgument(
            key, default_value=str(node_defaults.get(key, 0.0)),
            description='monitor_node 参数 %s' % key))

    node_params = [LaunchConfiguration('params_file')]
    for key in _STR_KEYS + _BOOL_KEYS + _INT_KEYS + _FLOAT_KEYS:
        node_params.append({key: LaunchConfiguration(key)})

    monitor_node = Node(
        package='cerberus_monitor_cpp',
        executable='monitor_node',
        name='cerberus_monitor',
        output='screen',
        parameters=node_params,
    )

    bridge_node = Node(
        package='cerberus_monitor_cpp',
        executable='remote_bridge',
        name='remote_bridge',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {'teleop_topic': LaunchConfiguration('teleop_topic')},
            {'teleop_mode': LaunchConfiguration('teleop_mode')},
        ],
        condition=IfCondition(LaunchConfiguration('with_bridge')),
    )

    return LaunchDescription(declare_args + [monitor_node, bridge_node])
