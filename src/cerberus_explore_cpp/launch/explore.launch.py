"""启动自主探索（上游 frontier_exploration_ros2 + Cerberus 状态桥接）。

正常路径：
  - 实车：mapping.launch.py explore:=true 在 slam + Nav2 之后 Include 本文件
  - 仿真：full.launch.py use_explore:=true 或探针 /mapping/start {explore:true}
          （探针直接 ros2 launch cerberus_explore_cpp explore.launch.py）

单独调试（已有 /map + slam + Nav2 在跑）：
  ros2 launch cerberus_explore_cpp explore.launch.py [use_sim_time:=true]
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('cerberus_explore_cpp')
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='仿真里用 /clock 时间（与 slam/Nav2 一致）'),
        Node(
            package='frontier_exploration_ros2',
            executable='frontier_explorer',
            name='frontier_explorer',
            output='screen',
            parameters=[
                os.path.join(share, 'config', 'explore_params.yaml'),
                {'use_sim_time': use_sim_time},
            ],
        ),
        Node(
            package='cerberus_explore_cpp',
            executable='explore_bridge',
            name='explore_bridge',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
