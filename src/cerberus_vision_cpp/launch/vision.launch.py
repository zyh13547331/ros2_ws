"""使用 YAML 默认值和类型化命令行参数启动 RDK X5 BPU 视觉节点。"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share_dir = get_package_share_directory('cerberus_vision_cpp')
    default_params = os.path.join(share_dir, 'config', 'vision_params.yaml')
    default_model = os.path.join(share_dir, 'models', 'yolo11n.bin')

    # 以包内 config/vision_params.yaml 作为默认值来源：修改 yaml 即生效；
    # 命令行 launch 参数（默认值取自 yaml）仍可覆盖，二者不会打架。
    # 想整体换一套参数时，直接覆盖 params_file 指向另一个 yaml 即可。
    with open(default_params, 'r', encoding='utf-8') as handle:
        defaults = yaml.safe_load(handle)['cerberus_vision_cpp']['ros__parameters']

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('model_path', default_value=default_model),
        DeclareLaunchArgument('input_topic', default_value=str(defaults['input_topic'])),
        DeclareLaunchArgument('infer_interval', default_value=str(defaults['infer_interval'])),
        DeclareLaunchArgument('infer_streams', default_value=str(defaults['infer_streams'])),
        DeclareLaunchArgument('perf_log', default_value=str(defaults['perf_log']).lower()),
        DeclareLaunchArgument(
            'confidence_threshold', default_value=str(defaults['confidence_threshold'])),
        DeclareLaunchArgument('start_camera', default_value=str(defaults['use_camera']).lower()),
        DeclareLaunchArgument('video_device', default_value=str(defaults['camera_device'])),
        DeclareLaunchArgument('camera_width', default_value=str(defaults['camera_width'])),
        DeclareLaunchArgument('camera_height', default_value=str(defaults['camera_height'])),
        DeclareLaunchArgument('camera_fps', default_value=str(defaults['camera_fps'])),
        # rqt 用调试图限制刷新率和宽度，降低 CPU、DDS 带宽和渲染负载。
        DeclareLaunchArgument(
            'debug_image_fps', default_value=str(defaults['debug_image_fps'])),
        DeclareLaunchArgument(
            'debug_image_width', default_value=str(defaults['debug_image_width'])),
        # 曝光参数只用于节点直接打开 V4L2 相机时；ROS 图像输入模式不使用它们。
        DeclareLaunchArgument('exposure_auto', default_value=str(defaults['exposure_auto']).lower()),
        DeclareLaunchArgument(
            'exposure_absolute', default_value=str(defaults['exposure_absolute'])),
        DeclareLaunchArgument('gain', default_value=str(defaults['gain'])),
        # 视觉总开关。false 时不做预处理/推理，只保留取流，CPU 占用可降一大截。
        # 运行中也能热切：ros2 param set /cerberus_vision_cpp vision_enabled false
        DeclareLaunchArgument(
            'vision_enabled',
            default_value=str(defaults.get('vision_enabled', True)).lower()),
        Node(
            package='cerberus_vision_cpp',
            executable='vision_node',
            name='cerberus_vision_cpp',
            # 【自愈】视觉节点是感知链入口，死了 /cerberus/detections 就断，
            # follow 和语义投影全部失效。重启后模型重新加载约 2~4s。
            # delay 给 5s：模型加载失败（路径错/内存不足）时避免快速刷屏。
            respawn=True,
            respawn_delay=5.0,
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'model_path': LaunchConfiguration('model_path'),
                    'input_topic': LaunchConfiguration('input_topic'),
                    'use_camera': ParameterValue(
                        LaunchConfiguration('start_camera'), value_type=bool),
                    'camera_device': LaunchConfiguration('video_device'),
                    'camera_width': ParameterValue(
                        LaunchConfiguration('camera_width'), value_type=int),
                    'camera_height': ParameterValue(
                        LaunchConfiguration('camera_height'), value_type=int),
                    'camera_fps': ParameterValue(
                        LaunchConfiguration('camera_fps'), value_type=int),
                    'infer_interval': ParameterValue(
                        LaunchConfiguration('infer_interval'), value_type=int),
                    'infer_streams': ParameterValue(
                        LaunchConfiguration('infer_streams'), value_type=int),
                    'perf_log': ParameterValue(
                        LaunchConfiguration('perf_log'), value_type=bool),
                    'debug_image_fps': ParameterValue(
                        LaunchConfiguration('debug_image_fps'), value_type=float),
                    'debug_image_width': ParameterValue(
                        LaunchConfiguration('debug_image_width'), value_type=int),
                    'confidence_threshold': ParameterValue(
                        LaunchConfiguration('confidence_threshold'), value_type=float),
                    'exposure_auto': ParameterValue(
                        LaunchConfiguration('exposure_auto'), value_type=bool),
                    'exposure_absolute': ParameterValue(
                        LaunchConfiguration('exposure_absolute'), value_type=int),
                    'gain': ParameterValue(
                        LaunchConfiguration('gain'), value_type=int),
                    'vision_enabled': ParameterValue(
                        LaunchConfiguration('vision_enabled'), value_type=bool),
                    'input_size': 640,
                },
            ],
            output='screen',
        ),
    ])
