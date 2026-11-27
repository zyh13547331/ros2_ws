"""单独启动 frontier 探索节点（调试用）。

正常路径是 `mapping.launch.py` 带 `explore:=true` 一起拉起它，这里只是
为了让"已经有 /map + slam + Nav2 在跑"时能单独试节点。

  ros2 launch cerberus_explore_cpp explore.launch.py
  ros2 run cerberus_explore_cpp explore_node --selftest    # 车下自检
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('cerberus_explore_cpp')
    return LaunchDescription([
        Node(
            package='cerberus_explore_cpp',
            executable='explore_node',
            name='explore_node',
            output='screen',
            parameters=[
                os.path.join(share, 'config', 'explore_params.yaml'),
                {'use_sim_time': False},
            ],
        ),
    ])
