"""启动 robot_localization EKF，用轮速 + IMU 生成 odom->base_footprint。

前置条件（缺一不可，否则 EKF 会静默丢弃输入）：
  1. 底盘必须关掉自己的 TF：
       ros2 launch cerberus_chassis chassis_driver.launch.py publish_tf:=false
  2. URDF 必须在跑（提供 base_footprint->imu_link 静态 TF）。
     实测：没起 description 时 EKF 拿不到 imu_link 的变换，会丢弃全部 IMU 数据，
     表现为 /odometry/filtered 的 yaw 恒为 0：
       ros2 launch cerberus_description description.launch.py

用法：
  ros2 launch cerberus_navigation ekf.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('cerberus_navigation'),
        'config', 'ekf_params.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock'),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            # 【自愈】EKF 负责发布 odom->base_footprint，它一死整条 TF 链断，
            # Nav2 的 costmap / planner 全部因等不到变换而失效。
            # respawn 后 EKF 从零开始积分，坐标会跳变一次；这是可接受的
            # 代价 —— 不 respawn 的话只能人工重启整栈。
            respawn=True,
            respawn_delay=2.0,
            parameters=[
                params_file,
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
        ),
    ])
