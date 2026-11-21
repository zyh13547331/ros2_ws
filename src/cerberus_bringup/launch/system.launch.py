"""整机 + 远程监控，一条命令拉起全部节点。

和 bringup.launch.py 的分工
---------------------------
  * bringup.launch.py  只负责「车」：底盘 / 雷达 / 相机 / EKF / 视觉 / 定位 /
                       Nav2 / 任务层 / RViz。
  * 本文件             在 bringup 之上补上远程链路：
                       1. monitor_node   MQTT 遥测搬运（纯转发）
                       2. remote_bridge  MQTT 命令 -> ROS 服务/动作（业务）
                       两者默认都起，且延后到任务层（44s）之后。

为什么 monitor 要延后
---------------------
MQTT 一上线就会报 telemetry；如果底盘还没使能、EKF 还没收敛、mode_manager
还没起，云端看到的是「设备在线但一堆 unknown」，很容易被误判成故障。
monitor_delay 默认 50s = bringup 的 task_delay(44s) + 6s 余量。

用法
----
  # 默认：跟随演示（任务层 follow + Nav2 + 远程链路）
  ros2 launch cerberus_bringup system.launch.py

  # 只跑导航，不要任务层
  ros2 launch cerberus_bringup system.launch.py use_task:=false

  # 车在家、只想远程看看遥测
  ros2 launch cerberus_bringup system.launch.py with_bridge:=false

  # 换 broker / 设备号
  ros2 launch cerberus_bringup system.launch.py \
      broker_host:=192.168.1.10 device_id:=cerberus_02

  # 无显示器时调参
  ros2 launch cerberus_bringup system.launch.py rviz:=true
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(package, launch_file, arguments, condition=None):
    """按包名 + 文件名 include 一个 launch，arguments 是 {名: 值} 字典。"""
    share = get_package_share_directory(package)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', launch_file)),
        launch_arguments=arguments.items(),
        condition=condition,
    )


def _value(context, name):
    """取一个 launch 参数的值，并去掉首尾空白。"""
    return LaunchConfiguration(name).perform(context).strip()


def _map_defaults():
    """按 bringup.launch.py 的同一套规则算默认值。

    为什么必须在这里算：父 launch 里一旦声明了同名参数（哪怕默认是空串），
    该值就会写进全局 launch context，被 include 的子 launch 读到，
    子 launch 自己的 DeclareLaunchArgument 不会把它改回来。
    之前这里把 map/slam_map 声明成 ''，结果 bringup 拿到的 map 是空，
    amcl 分支直接 return，Nav2 不启动，表现为「没有 map 坐标系」。
    """
    mapping_share = get_package_share_directory('cerberus_mapping')
    dirs = [
        os.path.join(mapping_share, 'maps'),
        os.path.expanduser('~/ros2_ws/src/cerberus_mapping/maps'),
    ]

    def pick(names, suffix):
        for name in names:
            for directory in dirs:
                path = os.path.join(directory, name + suffix)
                if os.path.isfile(path):
                    return path[:-len(suffix)] if suffix else path
        return ''

    # 有 .posegraph + .data 的优先（slam_toolbox 只认这一对）
    posegraphs = []
    for directory in dirs:
        if os.path.isdir(directory):
            posegraphs += [os.path.join(directory, f[:-len('.posegraph')])
                           for f in sorted(os.listdir(directory))
                           if f.endswith('.posegraph')]
    slam_map = next((p for p in posegraphs if os.path.isfile(p + '.data')),
                    posegraphs[0] if posegraphs else '')
    return pick(['room_1025', 'room_1029', 'room_1028'], '.yaml'), slam_map


def _monitor_defaults():
    """从 cerberus_monitor 的 monitor_params.yaml 读 broker/设备参数默认值。

    为什么不在这里写死：broker 地址会随现场变（本机回环 / Tailscale / 现场
    网关），只应该在一个地方维护。
    也不能把默认值声明成空串：父 launch 声明的同名参数写进全局 context 后，
    include 的子 launch 读到的是这个空串，monitor.launch 再把 '' 转 int 就炸
    （invalid literal for int()）。所以这里必须给出真值。
    """
    fallback = {
        'broker_host': '127.0.0.1',
        'broker_port': '1883',
        'device_id': 'cerberus_01',
        'mqtt_topic_prefix': 'cerberus',
        'mqtt_client_id': '',
    }
    try:
        share = get_package_share_directory('cerberus_monitor')
        path = os.path.join(share, 'config', 'monitor_params.yaml')
        with open(path, 'r', encoding='utf-8') as handle:
            data = yaml.safe_load(handle) or {}
        params = (data.get('cerberus_monitor') or {}).get('ros__parameters') or {}
    except (KeyError, OSError, yaml.YAMLError):
        return fallback
    return {key: str(params.get(key, value))
            for key, value in fallback.items()}


def _setup(context):
    """延迟值要在这里求值：TimerAction 的 period 必须是 float。

    空字符串的「路径型」参数不能直接透传：bringup 里 map/slam_map 的默认值
    是包内预置地图，传一个 '' 会把默认值覆盖成空，amcl 分支会直接判定
    「地图不存在」并跳过导航。所以这里求值后只保留非空项。
    """
    monitor_delay = float(_value(context, 'monitor_delay') or 50.0)

    bringup_args = {
        'use_task': LaunchConfiguration('use_task'),
        'task_mode': LaunchConfiguration('task_mode'),
        'use_navigation': LaunchConfiguration('use_navigation'),
        'use_vision': LaunchConfiguration('use_vision'),
        'use_camera': LaunchConfiguration('use_camera'),
        'use_semantic_projection': LaunchConfiguration(
            'use_semantic_projection'),
        'use_byte_tracker': LaunchConfiguration('use_byte_tracker'),
        'localization': LaunchConfiguration('localization'),
        'backend': LaunchConfiguration('backend'),
        'rviz': LaunchConfiguration('rviz'),
        'stagger': LaunchConfiguration('stagger'),
    }
    for key in ('map', 'slam_map', 'global_map', 'initial_pose'):
        if _value(context, key):
            bringup_args[key] = LaunchConfiguration(key)

    monitor_args = {
        'with_bridge': LaunchConfiguration('with_bridge'),
        # 这四个必须总是传（且非空）：父 launch 声明了就进全局 context，
        # 子 launch 会读到它，留空串会把子 launch 的默认值覆盖成 ''。
        'broker_host': LaunchConfiguration('broker_host'),
        'broker_port': LaunchConfiguration('broker_port'),
        'device_id': LaunchConfiguration('device_id'),
        'mqtt_topic_prefix': LaunchConfiguration('mqtt_topic_prefix'),
        'teleop_topic': LaunchConfiguration('teleop_topic'),
        'teleop_mode': LaunchConfiguration('teleop_mode'),
    }
    if _value(context, 'mqtt_client_id'):
        monitor_args['mqtt_client_id'] = LaunchConfiguration('mqtt_client_id')

    bringup = _include('cerberus_bringup', 'bringup.launch.py', bringup_args)

    # 网页面板的视频源：web_video_server 把 ROS 图像转成 MJPEG。
    # 不用 ffmpeg 直读 /dev/video0——相机被 OpenNI2 独占，V4L2 节点根本不存在。
    web_video = TimerAction(
        period=monitor_delay,
        actions=[Node(
            package='web_video_server',
            executable='web_video_server',
            name='web_video_server',
            output='screen',
            parameters=[{'port': int(_value(context, 'web_video_port') or 8090)}],
            condition=IfCondition(LaunchConfiguration('with_web_video')),
        )],
    )

    monitor = TimerAction(
        period=monitor_delay,
        actions=[_include(
            'cerberus_monitor', 'monitor.launch.py', monitor_args,
            condition=IfCondition(LaunchConfiguration('with_monitor')),
        )],
    )
    return [bringup, web_video, monitor]


def generate_launch_description():
    mqtt = _monitor_defaults()
    return LaunchDescription([
        # ---- 车辆侧（透传给 bringup.launch.py）----
        DeclareLaunchArgument(
            'use_task', default_value='true',
            description='是否启动任务层（mode_manager + 跟随节点）。'
                        '默认 true：完整演示要它；纯导航时设 false'),
        DeclareLaunchArgument(
            'task_mode', default_value='follow',
            description='任务层上电模式：idle / follow / waypoint / estop'),
        DeclareLaunchArgument(
            'use_navigation', default_value='true',
            description='是否启动 Nav2。跟随的 use_nav2 模式依赖它'),
        DeclareLaunchArgument(
            'use_vision', default_value='true',
            description='是否启动视觉节点'),
        DeclareLaunchArgument(
            'use_camera', default_value='true',
            description='是否启动深度相机（相机在别的终端起时设 false）'),
        DeclareLaunchArgument(
            'use_semantic_projection', default_value='true',
            description='是否启动语义障碍投影（/semantic_obstacles）'),
        DeclareLaunchArgument(
            'use_byte_tracker', default_value='true',
            description='是否启动 ByteTrack 跟踪（/cerberus/tracks）'),
        DeclareLaunchArgument(
            'localization', default_value='slam_toolbox',
            description='定位后端：slam_toolbox 或 amcl'),
        DeclareLaunchArgument(
            'map', default_value=_map_defaults()[0],
            description='【amcl 用】地图 yaml。默认取包内/源码目录里存在的那份；'
                        'localization:=slam_toolbox 时本参数被忽略'),
        DeclareLaunchArgument(
            'slam_map', default_value=_map_defaults()[1],
            description='【slam_toolbox 用】posegraph 路径前缀（不带扩展名）。'
                        '默认自动挑有 .posegraph+.data 的那个'),
        DeclareLaunchArgument(
            'global_map', default_value='',
            description='【slam_toolbox 用】全局栅格图 yaml，留空则用 '
                        '<slam_map>.yaml'),
        DeclareLaunchArgument(
            'initial_pose', default_value='',
            description='初始位姿 "x,y,yaw"，留空则不自动定位'),
        DeclareLaunchArgument(
            'backend', default_value='cartographer',
            description='建图后端名，仅用于雷达参数配对提示'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='是否启动 RViz'),
        DeclareLaunchArgument(
            'stagger', default_value='true',
            description='分步上电（false 仅排错用）'),

        # ---- 远程链路 ----
        DeclareLaunchArgument(
            'with_monitor', default_value='true',
            description='是否启动 MQTT 监控链路（monitor_node + remote_bridge）'),
        DeclareLaunchArgument(
            'with_bridge', default_value='true',
            description='是否启动 remote_bridge（命令下行）。'
                        'false 时只有遥测上行，收不到任何控制命令'),
        DeclareLaunchArgument(
            'broker_host', default_value=mqtt['broker_host'],
            description='MQTT broker 地址；默认取 monitor_params.yaml'),
        DeclareLaunchArgument(
            'broker_port', default_value=mqtt['broker_port'],
            description='MQTT broker 端口；默认取 monitor_params.yaml'),
        DeclareLaunchArgument(
            'device_id', default_value=mqtt['device_id'],
            description='设备号，决定 MQTT 主题 <prefix>/<device_id>/*；'
                        '默认取 monitor_params.yaml'),
        DeclareLaunchArgument(
            'mqtt_client_id', default_value='',
            description='MQTT client_id，留空由 driver 生成'),
        DeclareLaunchArgument(
            'mqtt_topic_prefix', default_value=mqtt['mqtt_topic_prefix'],
            description='MQTT 主题前缀；默认取 monitor_params.yaml'),
        DeclareLaunchArgument(
            'teleop_topic', default_value='cmd_vel_teleop',
            description='远程人工控制发布的话题。必须与 mode_manager 的 '
                        'source_teleop 一致，否则指令会被仲裁器丢掉'),
        DeclareLaunchArgument(
            'teleop_mode', default_value='teleop',
            description='teleop.enable 时切到的模式。空串表示不切模式'
                        '（此时若 mode_manager 在线，人工控制会被它发 0 覆盖）'),
        DeclareLaunchArgument(
            'monitor_delay', default_value='50.0',
            description='监控链路启动延迟(s)，需晚于任务层的 44s'),

        # ---- 视频（网页面板的 <img>）----
        DeclareLaunchArgument(
            'with_web_video', default_value='true',
            description='是否启动 web_video_server（MJPEG 视频流，面板视频卡用）'),
        DeclareLaunchArgument(
            'web_video_port', default_value='8090',
            description='web_video_server 端口'),

        OpaqueFunction(function=_setup),
    ])
