"""使用本包参数启动 Nav2，并提供常用的生命周期选项。

两种用法：
  1. 在线 SLAM 模式（默认，map 为空）
       只起 Nav2 导航部分，map->odom 由 slam_toolbox 提供。
         ros2 launch cerberus_navigation navigation.launch.py

  2. 加载已保存地图做点到点导航（map 非空）
       额外起 map_server + amcl：map_server 发 /map，amcl 用 /scan 定位并发布
       map->odom。此时不能再有 slam_toolbox，否则两个节点抢 map->odom。
         ros2 launch cerberus_navigation navigation.launch.py \\
           map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1023.yaml
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    """包含 Nav2 导航启动文件，并传入本包的参数文件。"""
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    params_file = os.path.join(
        get_package_share_directory('cerberus_navigation'),
        'config', 'nav2_params.yaml'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    map_yaml = LaunchConfiguration('map')

    # map 非空才起定位；空字符串表示走在线 SLAM（外层负责起 slam_toolbox）
    has_map = PythonExpression(["'", map_yaml, "' != ''"])

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'localization_launch.py')
        ),
        condition=IfCondition(has_map),
        launch_arguments={
            'namespace': '',
            'map': map_yaml,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'params_file': params_file,
        }.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'params_file': params_file,
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock'),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically activate Nav2 lifecycle nodes'),
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='已保存的地图 yaml 路径；给出则启动 map_server+amcl，'
                        '留空则依赖外部 SLAM 提供 map->odom'),
        localization,
        navigation,
    ])
