#!/usr/bin/env python3
# 远程监控启动文件：加载 config/monitor_params.yaml，并允许命令行逐项覆盖
#
# 用法：
#   ros2 launch cerberus_monitor monitor.launch.py
#   ros2 launch cerberus_monitor monitor.launch.py broker_host:=192.168.1.10
#   ros2 launch cerberus_monitor monitor.launch.py device_id:=cerberus_02 mqtt_client_id:=c02
#   ros2 launch cerberus_monitor monitor.launch.py params_file:=/path/to/my.yaml
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# 按类型分组，便于用 ParameterValue 显式定型：
# rclpy 会把命令行字符串按节点声明时的类型转换，但整数/浮点写成参数文件时
# 类型必须正确，否则会被当成字符串拒绝。
_STR_KEYS = (
    'broker_host', 'username', 'password', 'device_id', 'mqtt_client_id',
    'mqtt_topic_prefix', 'task_status_topic', 'odom_topic', 'task_command_topic',
    'mqtt_ca_certs',
)
_BOOL_KEYS = ('mqtt_tls', 'mqtt_tls_insecure')
_INT_KEYS = ('broker_port', 'keepalive', 'qos')
_FLOAT_KEYS = ('position_interval',)


def generate_launch_description():
    share_dir = get_package_share_directory('cerberus_monitor')
    default_params = os.path.join(share_dir, 'config', 'monitor_params.yaml')

    # 以包内 config/monitor_params.yaml 作为默认值来源：改 yaml 即生效；
    # 命令行 launch 参数（默认值取自 yaml）仍可覆盖，二者不会打架。
    # 想整体换一套参数时，直接覆盖 params_file 指向另一个 yaml 即可。
    with open(default_params, 'r', encoding='utf-8') as handle:
        raw_defaults = yaml.safe_load(handle)
    defaults = raw_defaults['cerberus_monitor']['ros__parameters']
    # remote_bridge 是**另一个节点段**，默认值要单独取：
    # teleop_topic / teleop_mode 只在它下面，monitor_node 不认这两个键。
    bridge_defaults = raw_defaults.get('remote_bridge', {}).get(
        'ros__parameters', {})

    # 每个 yaml 键都暴露成同名 launch 参数，保证「launch 参数名 == 节点参数名」
    declare_args = [
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='参数文件路径，默认为包内 config/monitor_params.yaml'),
        # 业务逻辑桥默认关闭：只跑遥测搬运时行为与以前完全一致，
        # 需要远程派发任务/人工控制时再显式打开。
        DeclareLaunchArgument(
            'with_bridge', default_value='false',
            description='是否同时启动 remote_bridge（MQTT 命令 -> ROS 业务接口）'),
        # 这两个只对 remote_bridge 生效。暴露成 launch 参数是为了让
        # system.launch.py 能把「网页 -> 人工控制」这条链路一次性配好，
        # 而不用为了改一个话题名去改 yaml。
        DeclareLaunchArgument(
            'teleop_topic',
            default_value=str(bridge_defaults.get('teleop_topic', 'cmd_vel_teleop')),
            description='人工控制发布的话题，必须与 mode_manager.source_teleop 一致'),
        DeclareLaunchArgument(
            'teleop_mode',
            default_value=str(bridge_defaults.get('teleop_mode', 'teleop')),
            description='teleop.enable 时切到的模式，留空表示不切'),
    ]
    for key in _STR_KEYS:
        declare_args.append(DeclareLaunchArgument(
            key, default_value=str(defaults[key]),
            description=f'监控桥参数 {key}'))
    for key in _INT_KEYS:
        declare_args.append(DeclareLaunchArgument(
            key, default_value=str(defaults[key]),
            description=f'监控桥参数 {key}（整数）'))
    for key in _BOOL_KEYS:
        declare_args.append(DeclareLaunchArgument(
            key, default_value=str(defaults[key]).lower(),
            description=f'监控桥参数 {key}（true/false）'))
    for key in _FLOAT_KEYS:
        declare_args.append(DeclareLaunchArgument(
            key, default_value=str(defaults[key]),
            description=f'监控桥参数 {key}（浮点秒）'))

    # 字符串直接传不会歧义；数值必须显式定型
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

    monitor_node = Node(
        package='cerberus_monitor',
        # 可执行文件名与节点名同为 monitor_node，不要写成包名 cerberus_monitor
        executable='monitor_node',
        name='cerberus_monitor',
        output='screen',
        # 先加载 yaml，再用 launch 参数逐项覆盖（后者优先级更高，不会互相覆盖）
        parameters=[LaunchConfiguration('params_file'), overrides],
    )

    # 业务逻辑桥：独立进程、独立 MQTT client_id，参数取 yaml 里的
    # remote_bridge 段。它只解释命令，不做遥测搬运。
    #
    # overrides 必须一起传：否则 `broker_host:=...` 只改到 monitor_node，
    # bridge 仍去连 yaml 里的旧地址，表现为「遥测有、指令没反应」。
    # bridge 未声明的键（position_interval/odom_topic 等）会被 rclpy 忽略。
    bridge_node = Node(
        package='cerberus_monitor',
        executable='remote_bridge',
        name='remote_bridge',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            overrides,
            {'teleop_topic': LaunchConfiguration('teleop_topic'),
             'teleop_mode': LaunchConfiguration('teleop_mode')},
        ],
        condition=IfCondition(LaunchConfiguration('with_bridge')),
    )

    return LaunchDescription(declare_args + [monitor_node, bridge_node])
