# 启动机器人模型相关节点；rviz 参数控制是否额外打开模型可视化。
#   1. robot_state_publisher  读 URDF，发布 TF 坐标变换
#   2. joint_state_publisher  发布关节状态（**默认关闭**，见下）
#   3. rviz2                  可视化
# 运行：ros2 launch cerberus_description description.launch.py
#
# 【2026-12-11】joint_state_publisher 默认不再启动。
# 理由：cerberus.urdf.xacro 里 11 个关节【全部是 type="fixed"】
# （无 revolute/continuous/prismatic），robot_state_publisher 会把 fixed
# 关节直接发到 /tf_static（transient_local，只发一次），根本不需要
# /joint_states 输入。而 joint_state_publisher 是 Python 进程，实测常驻
# 3.2% CPU / 65MB 内存，每秒发一条空 JointState，纯冗余。
# 以后加云台等可动关节时，把 use_joint_state_publisher:=true 打开即可。

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # 安装目录下的 xacro 模型文件
    pkg_share = get_package_share_directory('cerberus_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'cerberus.urdf.xacro')

    # 启动时展开 xacro 得到 URDF 文本，作为 robot_description 参数下发。
    # ParameterValue 显式声明为 str，否则 ROS2 会按 YAML 解析并报类型错误
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]),
        value_type=str
    )

    # 读 robot_description，结合 /joint_states 发布 TF（base_footprint -> base_link -> 各部件）
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        # 【自愈】rsp 是整棵静态 TF 树（base_footprint->laser/camera/imu/...）
        # 的唯一发布者。它一死，所有传感器 TF 消失，感知和导航立刻全崩。
        output='screen',
        respawn=True,
        respawn_delay=2.0,
    )

    # 发布 /joint_states。履带式底盘全部是 fixed 关节（无转动自由度），
    # robot_state_publisher 已把 fixed 关节发到 /tf_static，本节点只发空消息。
    # 默认关闭；加可动关节后再打开。
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        output='screen',
        condition=IfCondition(
            LaunchConfiguration('use_joint_state_publisher')),
    )

    # 可视化机器人模型、TF 树与传感器数据；用包内自带的 rviz 配置启动。
    # rviz:=false 可关掉，供上层 bringup 包统一只起一个 rviz，
    # 避免同时出现两个 rviz2
    rviz_config = os.path.join(pkg_share, 'rviz', 'description.rviz')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    declare_rviz = DeclareLaunchArgument(
        'rviz', default_value='false',
        description='是否启动 rviz2（建图时由上层 launch 置 false）')

    declare_jsp = DeclareLaunchArgument(
        'use_joint_state_publisher', default_value='false',
        description='是否启动 joint_state_publisher。本车 URDF 全部是 fixed '
                    '关节，robot_state_publisher 直接发 /tf_static，'
                    '不需要 /joint_states，默认关闭以省一个常驻进程。'
                    '以后加云台/机械臂等可动关节时置 true。')

    # 按顺序启动：先发 TF 与关节状态，rviz2 最后读
    return LaunchDescription([
        declare_rviz,
        declare_jsp,
        robot_state_publisher,
        joint_state_publisher,
        rviz,
    ])
