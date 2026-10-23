"""整机启动入口；可通过参数控制是否启动视觉和导航包。"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    desc_dir = get_package_share_directory('cerberus_description')
    chassis_dir = get_package_share_directory('cerberus_chassis')
    ydlidar_dir = get_package_share_directory('ydlidar_ros2_driver')
    mapping_dir = get_package_share_directory('cerberus_mapping')
    vision_dir = get_package_share_directory('cerberus_vision')
    navigation_dir = get_package_share_directory('cerberus_navigation')

    # 机器人模型和 TF。
    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_dir, 'launch', 'description.launch.py')
        )
    )

    # 显式传 params_file 是必须的：底盘和雷达的 launch 都声明了这个名字，
    # 而 launch 的 launch_configurations 是全局的、不隔离，
    # DeclareLaunchArgument 又只在“名字还没被设置”时才写默认值，
    # 不显式传的话雷达会读到底盘那份 yaml → 找不到自己的键 → 退回内置默认
    # （实测症状：cannot bind to [serial port:/dev/ydlidar] [baudrate:230400]）
    chassis = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(chassis_dir, 'launch', 'chassis_driver.launch.py')
        ),
        launch_arguments=[(
            'params_file',
            os.path.join(chassis_dir, 'config', 'params.yaml'),
        )],
    )

    # 同理，雷达也显式传。用 X4.yaml：型号对应文件，
    # DTR 使能/单通道等本板修正都在里面
    ydlidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ydlidar_dir, 'launch', 'ydlidar_launch.py')
        ),
        launch_arguments=[(
            'params_file',
            os.path.join(ydlidar_dir, 'params', 'X4.yaml'),
        )],
    )

    # SLAM 延迟启动，等待模型、底盘与雷达先完成初始化。
    # 直接 include cerberus_mapping 的 launch，不再自己起 slam_toolbox 节点：
    # slam_params.yaml 用哪个、参数怎么设，由 mapping 包自己负责，
    # 这里只决定“什么时候起”
    # rviz:=false —— mapping 自带的那份 rviz 是建图配置（Fixed Frame=map），
    # 这里压掉，界面统一由下面的 rviz 出，否则会同时冒出两个 rviz2 窗口
    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mapping_dir, 'launch', 'mapping.launch.py')
        ),
        launch_arguments=[('rviz', 'false')],
    )

    mapping_delayed = TimerAction(
        period = 3.0, #延迟三秒
        actions = [mapping]
    )

    # Nav2 使用 SLAM 发布的 map->odom、底盘的 odom->base_footprint、
    # 雷达 /scan 和 chassis_driver 的 /cmd_vel 接口。
    use_navigation = LaunchConfiguration('use_navigation')
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(navigation_dir, 'launch', 'navigation.launch.py')
        ),
        condition=IfCondition(use_navigation),
        launch_arguments=[
            ('use_sim_time', 'false'),
            ('autostart', 'true'),
        ],
    )

    navigation_delayed = TimerAction(
        period=7.0,
        actions=[navigation],
    )

    # 视觉延迟启动；use_vision:=false 可关闭。
    # 直接 include cerberus_vision 自己的 launch，相机/模型等参数由该包自理。
    # vision 声明的是 model_path/camera_* 等名字，与底盘、雷达的 params_file 不冲突，
    # 所以不需要像 params_file 那样强制显式传值。
    # 延迟 2s：等 /dev/video0 与 NPU 驱动就绪，避免相机打不开使视觉链路直接退出。
    use_vision = LaunchConfiguration('use_vision')
    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(vision_dir, 'launch', 'vision.launch.py')
        ),
        condition=IfCondition(use_vision),
    )

    vision_delayed = TimerAction(
        period = 2.0,
        actions = [vision]
    )

    # RViz 最后启动并加载建图配置。
    # 必须带 -d：rviz2 默认配置里没有 Map 显示项，看不到地图。
    # mapping.rviz 的 Map 显示项 Durability 是 Transient Local，
    # 才能收到 slam_toolbox latch 的 /map
    rviz = Node(
        package= 'rviz2',
        executable= 'rviz2',
        arguments=['-d', os.path.join(mapping_dir, 'rviz', 'mapping.rviz')],
        output = 'screen'
    )

    rviz_delayed = TimerAction(
        period = 5.0,
        actions = [rviz]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_vision', default_value='true',
            description='是否随整机启动视觉节点 (cerberus_vision)'),
        DeclareLaunchArgument(
            'use_navigation', default_value='true',
            description='是否随整机启动 Nav2 导航 (cerberus_navigation)'),

        description,
        chassis,
        ydlidar,

        vision_delayed,

        mapping_delayed,
        navigation_delayed,

        rviz_delayed,
    ])
