import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # 各包路径
    desc_dir = get_package_share_directory('cerberus_description')
    chassis_dir = get_package_share_directory('cerberus_chassis')
    ydlidar_dir = get_package_share_directory('ydlidar_ros2_driver')
    mapping_dir = get_package_share_directory('cerberus_mapping')

    # 1. URDF
    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_dir, 'launch', 'description.launch.py')
        )
    )

    # 2. 底盘驱动
    chassis = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(chassis_dir, 'launch', 'chassis_driver.launch.py')
        )
    )

    # 3. 雷达
    # 用 X4.yaml：型号对应文件，DTR/单通道等本板修正都在里面；
    # 显式写出来，避免以后被别的默认值替换
    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ydlidar_dir, 'launch', 'ydlidar_launch.py')
        ),
        launch_arguments=[(
            'params_file',
            os.path.join(ydlidar_dir, 'params', 'X4.yaml'),
        )],
    )

    # 4. slam_toolbox
    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[
            os.path.join(mapping_dir, 'config', 'slam_params.yaml'),
            {'use_sim_time': False}
        ],
        output='screen'
    )

    return LaunchDescription([
        description,
        chassis,
        lidar,
        slam,
    ])