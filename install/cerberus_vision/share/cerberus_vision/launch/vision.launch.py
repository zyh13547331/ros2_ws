import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    default_model = os.path.join(
        get_package_share_directory('cerberus_vision'),
        'models', 'yolov8n.om'
    )

    return LaunchDescription([
        DeclareLaunchArgument('model_path', default_value=default_model),
        DeclareLaunchArgument('input_topic', default_value='/image_raw'),
        DeclareLaunchArgument('infer_interval', default_value='3'),
        DeclareLaunchArgument('confidence_threshold', default_value='0.5'),

        Node(
            package='cerberus_vision',
            executable='vision_node',
            name='cerberus_vision',
            parameters=[{
                'model_path': LaunchConfiguration('model_path'),
                'input_topic': LaunchConfiguration('input_topic'),
                'infer_interval': LaunchConfiguration('infer_interval'),
                'confidence_threshold': LaunchConfiguration('confidence_threshold'),
                'input_size': 640,
                'force_fp16': True,
            }],
            output='screen',
        ),
    ])
