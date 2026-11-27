#!/usr/bin/env python3
# 监控链路启动文件：monitor_node + remote_bridge（均可独立开关）。
#
# 原 cerberus_monitor（ament_python）已整个撤出 src —— 它只剩 launch 和
# yaml，没有任何 Python 节点代码。历史实现见
# _archive/python_impl/cerberus_monitor/。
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
from launch_ros.parameter_descriptions import ParameterValue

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
                bridge_defaults.get('teleop_topic', 'cmd_vel_teleop')),
            description='人工控制速度话题，必须与 mode_manager.source_teleop 一致'),
        DeclareLaunchArgument(
            'teleop_mode', default_value=str(
                bridge_defaults.get('teleop_mode', 'teleop')),
            description='teleop.enable 时切到的模式，留空表示不切'),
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

    # 数值与布尔参数必须显式定型。rclcpp 的类型检查比 rclpy 严得多：
    # launch 传下来的都是字符串，声明成 int 的参数收到 "1883" 会直接抛
    # "Wrong parameter type" 让节点起不来（Python 版靠 rclpy 自动转换，
    # 移植时这一段必须补上，否则整条遥测链路一开机就死）。
    overrides = {key: LaunchConfiguration(key) for key in _STR_KEYS}
    overrides.update({
        key: ParameterValue(LaunchConfiguration(key), value_type=int)
        for key in _INT_KEYS
    })
    overrides.update({
        key: ParameterValue(LaunchConfiguration(key), value_type=bool)
        for key in _BOOL_KEYS
    })
    overrides.update({
        key: ParameterValue(LaunchConfiguration(key), value_type=float)
        for key in _FLOAT_KEYS
    })

    node_params = [LaunchConfiguration('params_file'), overrides]

    monitor_node = Node(
        package='cerberus_monitor_cpp',
        executable='monitor_node',
        name='cerberus_monitor',
        output='screen',
        parameters=node_params,
        # 下行报文畸形（云端口径变更、网页直发对象）曾把节点打死，
        # 而它负责整条遥测上行，一死就等于网页全瞎。让 launch 兜底重启。
        respawn=True,
        respawn_delay=2.0,
    )

    bridge_node = Node(
        package='cerberus_monitor_cpp',
        executable='remote_bridge',
        name='remote_bridge',
        output='screen',
        # overrides 必须一起传：否则 broker_host:=... 只改到 monitor_node，
        # bridge 仍去连 yaml 里的旧地址，表现为「遥测有、指令没反应」。
        # bridge 未声明的键（position_interval/odom_topic 等）会被 rclcpp 忽略。
        parameters=[
            LaunchConfiguration('params_file'),
            overrides,
            {'teleop_topic': LaunchConfiguration('teleop_topic'),
             'teleop_mode': LaunchConfiguration('teleop_mode')},
        ],
        condition=IfCondition(LaunchConfiguration('with_bridge')),
    )

    return LaunchDescription(declare_args + [monitor_node, bridge_node])
