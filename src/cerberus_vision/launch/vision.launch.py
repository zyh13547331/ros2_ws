import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """生成视觉节点启动描述。

    模型默认从安装后的 models 目录加载；启动参数允许覆盖模型路径、
    图像输入话题、推理帧间隔和置信度阈值。
    """
    default_model = os.path.join(
        get_package_share_directory('cerberus_vision'),
        'models', 'yolov8n.om'
    )

    return LaunchDescription([
        # 可通过 ros2 launch 的 name:=value 形式覆盖这些默认值。
        DeclareLaunchArgument('model_path', default_value=default_model),
        DeclareLaunchArgument('input_topic', default_value='/image_raw'),
        DeclareLaunchArgument('infer_interval', default_value='3'),
        DeclareLaunchArgument('confidence_threshold', default_value='0.5'),

        Node(
            package='cerberus_vision',
            executable='vision_node',
            name='cerberus_vision',
            # launch 参数传入节点；模型输入尺寸和输入精度配置在此固定。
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
