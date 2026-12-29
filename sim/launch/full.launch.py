#!/usr/bin/env python3
"""sim/launch/full.launch.py —— 第二阶段全链路仿真总入口（x86 无头）。

在当前进度下已接：Gazebo/robot、相机桥、SLAM(可选)、Nav2(可选)、任务层(可选)。
其余模块（目标/检测、语音/云端、视频、MQTT、探针、底盘固件+driver）按任务逐步接入。
"""

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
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
    ('rviz', 'false'),
    ('use_task', 'true'),
    ('task_mode', 'idle'),
    # 仿真自主探索：在已启动的 slam + Nav2 上额外拉起
    # cerberus_explore_cpp/explore.launch.py（frontier_explorer + explore_bridge）。
    # 打开时隐含 use_task=true、task_mode=waypoint（explore 只在 waypoint 模式发目标）。
    ('use_explore', 'false'),
    ('ws_dir', ''),
    ('task_params', ''),
    ('follow_force_nav2', 'false'),
    ('use_vision', 'true'),
    ('use_person', 'false'),
    ('person_x', '1.5'),
    ('person_y', '0.0'),
    ('person_ghost', 'false'),
    ('use_voice_sim', 'true'),
    ('use_cloud', 'true'),
    ('use_mock_cloud', 'true'),
    ('use_video', 'true'),
    ('use_monitor', 'true'),
    ('use_mqtt_broker', 'true'),
    ('use_probe', 'true'),
    ('use_chassis_driver', 'true'),
    ('odom_source', 'ground_truth'),
    ('log_dir', '/home/yuhao9/cerberus/sim/logs'),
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
    world = _s(context, 'world') or os.path.join(share, 'world', 'cerberus_sim_apartment.world')
    gui = _s(context, 'gui')
    z = _s(context, 'z')
    use_slam = _b(context, 'use_slam')
    use_nav = _b(context, 'use_nav')
    use_rviz = _b(context, 'rviz')
    use_task = _b(context, 'use_task')
    task_mode = _s(context, 'task_mode')
    use_explore = _b(context, 'use_explore')
    ws_dir = _s(context, 'ws_dir') or os.getcwd()
    if use_explore:
        if not (use_slam and use_nav):
            raise RuntimeError(
                'use_explore:=true 需要 use_slam:=true 且 use_nav:=true')
        # 探索节点只在 waypoint 模式下发目标；没任务层/模式不是 waypoint 会一直
        # 停在 paused_mode，车不动。
        use_task = True
        if task_mode in ('', 'idle'):
            task_mode = 'waypoint'
    task_params = _s(context, 'task_params')
    follow_force_nav2 = _s(context, 'follow_force_nav2')
    use_chassis_driver = _b(context, 'use_chassis_driver')
    odom_source = _s(context, 'odom_source').strip().lower() or 'ground_truth'
    if odom_source not in ('ground_truth', 'wheel'):
        raise RuntimeError(
            f"odom_source 非法: '{odom_source}'（可选 ground_truth / wheel）")
    use_vision = _b(context, 'use_vision')
    use_person = _b(context, 'use_person')
    person_x = _s(context, 'person_x')
    person_y = _s(context, 'person_y')
    person_ghost = _b(context, 'person_ghost')
    use_voice_sim = _b(context, 'use_voice_sim')
    use_cloud = _b(context, 'use_cloud')
    use_mock_cloud = _b(context, 'use_mock_cloud')
    use_video = _b(context, 'use_video')
    use_monitor = _b(context, 'use_monitor')
    use_mqtt_broker = _b(context, 'use_mqtt_broker')
    use_probe = _b(context, 'use_probe')
    log_dir = _s(context, 'log_dir')
    firmware_model = _s(context, 'firmware_model').strip() or 'ideal'
    if firmware_model not in ('ideal', 'physical'):
        raise RuntimeError(
            f"firmware_model 非法: '{firmware_model}'（可选 ideal / physical）")
    driver_compensation = _s(context, 'driver_compensation').strip().lower()
    firmware_stall = _s(context, 'firmware_stall').strip().lower()
    if firmware_stall not in ('', 'left', 'right', 'both'):
        raise RuntimeError(
            f"firmware_stall 非法: '{firmware_stall}'（可选 '' / left / right / both）")

    # 里程计来源二选一（CF 的 odom->base_footprint 只能有一个发布者）：
    #   ground_truth（默认）：p3d 真值直接发 /odom + odom_tf 发 TF，SLAM/Nav2/
    #     遥测都用它；chassis_driver 照常跑闭环，但轮式里程计改发 /wheel_odom
    #     且不发布 TF，避免 GUI 低实时率下按墙上时钟积分导致地图叠影。
    #   wheel：旧行为，p3d 发 /ground_truth/odom，chassis_driver 的 /odom + TF
    #     给 SLAM/Nav2 用（用于验证真实底盘里程计链路）。
    if use_chassis_driver and odom_source == 'ground_truth':
        gt_odom_topic = '/odom'
        odom_topic = '/odom'
        use_odom_tf = 'true'
        enable_imu = 'false'
        cmd_vel_topic = 'cmd_vel_sim'
        driver_publish_tf = False
    elif use_chassis_driver:
        gt_odom_topic = '/ground_truth/odom'
        odom_topic = '/ground_truth/odom'
        use_odom_tf = 'false'
        enable_imu = 'false'
        cmd_vel_topic = 'cmd_vel_sim'
        driver_publish_tf = True
    else:
        gt_odom_topic = '/odom'
        odom_topic = '/odom'
        use_odom_tf = 'true'
        enable_imu = 'true'
        cmd_vel_topic = 'cmd_vel_mux' if use_task else 'cmd_vel'
        driver_publish_tf = True

    actions = []
    actions.append(LogInfo(msg=(
        f'[full] slam={use_slam} nav={use_nav} task={use_task}({task_mode}) '
        f'chassis_driver={use_chassis_driver} odom_source={odom_source} '
        f'odom_topic={odom_topic} cmd_vel_topic={cmd_vel_topic}')))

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

    if use_chassis_driver:
        if driver_compensation in ('true', '1', 'yes'):
            comp = True
        elif driver_compensation in ('false', '0', 'no'):
            comp = False
        else:
            comp = (firmware_model != 'ideal')
        stall_left = firmware_stall in ('left', 'both')
        stall_right = firmware_stall in ('right', 'both')
        firmware = Node(
            package='cerberus_sim', executable='sim_chassis_firmware',
            name='sim_chassis_firmware',
            parameters=[{
                'use_sim_time': sim_time_flag,
                'pty_link': '/tmp/cerberus_chassis_pty',
                'firmware_model': firmware_model,
                'config_file': os.path.join(share, 'config', 'firmware.yaml'),
                'ground_truth_odom_topic': gt_odom_topic,
                'sim_cmd_topic': '/cmd_vel_sim',
                'track_mm': 324.0,
                'stall_left': stall_left,
                'stall_right': stall_right,
            }],
            output='screen',
        )
        actions.append(TimerAction(period=0.0, actions=[firmware]))

        chassis_params_file = os.path.join(
            get_package_share_directory('cerberus_chassis_cpp'),
            'config', 'params.yaml')
        driver_overrides = {
            'use_sim_time': sim_time_flag,
            'port': '/tmp/cerberus_chassis_pty',
            'publish_tf': driver_publish_tf,
            'lidar_watchdog_enabled': False,
        }
        if not comp:
            driver_overrides.update({
                'wheel_deadband_mmps': 0.0,
                'wheel_deadband_floor_mmps': 0.0,
                'wheel_dither_enabled': False,
                'deadband_online_enabled': False,
            })
        chassis_driver = Node(
            package='cerberus_chassis_cpp', executable='chassis_driver',
            name='chassis_driver',
            parameters=[chassis_params_file, driver_overrides],
            # 与 bringup.launch.py 一致：有任务层时走 mode_manager 的 mux，
            # 否则直接订阅 /cmd_vel（Nav2/teleop/云端指令需经此通路）
            remappings=(
                [('cmd_vel', 'cmd_vel_mux' if use_task else 'cmd_vel')]
                + ([('odom', '/wheel_odom')]
                   if use_chassis_driver and odom_source == 'ground_truth' else [])
            ),
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        )
        actions.append(TimerAction(period=2.0, actions=[chassis_driver]))

        # 与实车 bringup 一致：把底盘发布的 ultrasonic/{left,center,right}
        # 转成 /ultrasonic_points 点云，供 Nav2 local_costmap 的近距避障源。
        ultrasonic_cloud = Node(
            package='cerberus_chassis_cpp', executable='ultrasonic_cloud_node',
            name='ultrasonic_cloud', output='screen', respawn=True,
            respawn_delay=2.0,
            parameters=[{
                'use_sim_time': sim_time_flag,
                'base_frame': 'base_footprint',
                'output_topic': '/ultrasonic_points',
                'arc_points': 5,
                'max_range': 1.5,
                'stale_timeout': 0.5,
                'point_z': 0.12,
                'publish_hz': 3.0,
            }],
        )
        actions.append(TimerAction(period=4.0, actions=[ultrasonic_cloud]))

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
            parameters=[{'use_sim_time': sim_time_flag,
                         'initial_x': float(person_x),
                         'initial_y': float(person_y)}],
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

    if use_mock_cloud:
        try:
            sim_prefix = get_package_prefix('cerberus_sim')
        except Exception:
            sim_prefix = os.path.join(SIM_ROOT, '..', 'build', 'sim', 'install')
        mock_exe = os.path.join(sim_prefix, 'lib', 'cerberus_sim', 'mock_cloud_server')
        mock_cloud = ExecuteProcess(
            cmd=[mock_exe, '--host', '127.0.0.1', '--port', '8300',
                 '--rules', os.path.join(share, 'config', 'mock_cloud_rules.yaml'),
                 '--log', os.path.join(log_dir, 'mock_cloud_requests.jsonl')],
            output='screen',
        )
        actions.append(mock_cloud)

    if use_voice_sim:
        voice_sim = Node(
            package='cerberus_sim', executable='sim_voice_text', name='sim_voice_text',
            parameters=[{'use_sim_time': sim_time_flag}],
            output='screen',
        )
        actions.append(TimerAction(period=1.0, actions=[voice_sim]))

    if use_cloud:
        cloud = Node(
            package='cerberus_cloud_cpp', executable='cloud_gateway_node', name='cloud_gateway',
            parameters=[{
                'use_sim_time': sim_time_flag,
                'cloud_url': 'http://127.0.0.1:8300',
                'tts_engine': 'none',
                'enabled': True,
                'chat_enabled': True,
                'confirm_required': False,
                'maps_dir': '',
                'odom_topic': '/odometry/filtered',
                'odom_fallback_topic': '/odom',
            }],
            output='screen',
        )
        actions.append(TimerAction(period=4.0, actions=[cloud]))

    if use_video:
        video = Node(
            package='cerberus_video_cpp', executable='mjpeg_relay', name='mjpeg_relay',
            parameters=[{
                'use_sim_time': sim_time_flag,
                'host': '127.0.0.1',
                'port': 8090,
                'topic': '/camera/color/image_raw',
            }],
            output='screen',
        )
        actions.append(TimerAction(period=2.0, actions=[video]))

    if use_mqtt_broker:
        try:
            sim_prefix = get_package_prefix('cerberus_sim')
        except Exception:
            sim_prefix = os.path.join(SIM_ROOT, '..', 'build', 'sim', 'install')
        broker_exe = os.path.join(sim_prefix, 'lib', 'cerberus_sim', 'mini_mqtt_broker')
        mqtt_broker = ExecuteProcess(
            cmd=[broker_exe, '--host', '127.0.0.1', '--port', '1883',
                 '--log', os.path.join(log_dir, 'mqtt_broker.jsonl')],
            output='screen',
        )
        actions.append(mqtt_broker)

    if use_monitor:
        monitor = Node(
            package='cerberus_monitor_cpp', executable='monitor_node', name='cerberus_monitor',
            parameters=[{
                'use_sim_time': sim_time_flag,
                'broker_host': '127.0.0.1',
                'broker_port': 1883,
                'keepalive': 30,
                'qos': 1,
                'username': '',
                'password': '',
                'device_id': 'cerberus_01',
                'mqtt_topic_prefix': 'cerberus',
                'position_interval': 1.0,
                'task_status_topic': '/cerberus/task/status',
                'odom_topic': 'odom',
                'task_command_topic': 'task_command',
            }],
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        )
        actions.append(TimerAction(period=4.0, actions=[monitor]))

    if use_cloud or use_monitor:
        remote_bridge = Node(
            package='cerberus_monitor_cpp', executable='remote_bridge', name='remote_bridge',
            parameters=[{
                'use_sim_time': sim_time_flag,
                'broker_host': '127.0.0.1',
                'broker_port': 1883,
                'device_id': 'cerberus_01',
                'mqtt_topic_prefix': 'cerberus',
                'qos': 1,
                'keepalive': 30,
                'teleop_topic': 'cmd_vel_teleop',
                'teleop_mode': 'teleop',
                'indoor_mode': 'waypoint',
                'telemetry_interval': 1.0,
                'odom_topic': 'odom',
            }],
            output='screen',
        )
        actions.append(TimerAction(period=2.0, actions=[remote_bridge]))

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

    if use_explore:
        # 复用真实探索集成：frontier_exploration_ros2（算法）+ explore_bridge（状态）。
        explore_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('cerberus_explore_cpp'),
                    'launch', 'explore.launch.py')
            ),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        )
        # Nav2 在 12s 才起、激活还要十几秒；探索节点自己会等 /map + action
        # server + 足够大的地图，这里留足余量避免早期空图。
        actions.append(TimerAction(period=20.0, actions=[explore_launch]))

    if use_rviz:
        rviz_node = Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', os.path.join(
                get_package_share_directory('cerberus_mapping'),
                'rviz', 'mapping.rviz')],
            parameters=[{'use_sim_time': sim_time_flag}],
            output='screen',
        )
        actions.append(TimerAction(period=14.0, actions=[rviz_node]))

    if use_probe:
        probe = Node(
            package='cerberus_probe_cpp', executable='ros_probe_cpp', name='ros_probe',
            # 与实车一致跑可写探针（不加 --read-only）：网页的地图保存/删除、
            # POI、模块配置、建图/探索启停都要在仿真里真跑一遍；
            # --sim 只改写仿真做不到的底层动作（systemd 启停、语音硬件）的返回文案，
            # 并把模块配置文件指到 /tmp 可写位置。
            arguments=['--host', '127.0.0.1', '--port', '8095',
                       '--sim', '--ws-dir', ws_dir,
                       '--modules-file', '/tmp/cerberus-sim-modules'],
            output='screen',
        )
        actions.append(TimerAction(period=5.0, actions=[probe]))

    return actions


def generate_launch_description():
    declarations = []
    for name, default in ARG_DEFAULTS:
        declarations.append(DeclareLaunchArgument(name, default_value=default))
    return LaunchDescription(declarations + [OpaqueFunction(function=_launch)])
