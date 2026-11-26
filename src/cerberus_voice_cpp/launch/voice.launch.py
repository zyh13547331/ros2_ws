"""语音控制节点启动文件。

单独跑：
  ros2 launch cerberus_voice_cpp voice.launch.py
  ros2 launch cerberus_voice_cpp voice.launch.py wake_word:=小狗 alsa_device:=plughw:1,0

离线自检（对着麦克风不方便时，用一段 wav 验证整条 VAD+识别+意图链路）：
  ros2 launch cerberus_voice_cpp voice.launch.py \
      test_wav:=/root/models/.../morning_scene.wav

bringup 集成：语音只依赖 mode_manager 的服务，不碰传感器，可独立启停；
需要常驻就在 cerberus_bringup_cpp 里 IncludeLaunchDescription 本文件。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('cerberus_voice_cpp')
    params_file = LaunchConfiguration('params_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(share, 'config', 'voice_params.yaml'),
            description='语音节点参数文件'),
        # 这几个高频调整项直接做成 launch 参数，省得每次改 yaml。
        # 注意：默认值必须与 yaml 里的一致，否则会把 yaml 覆盖掉。
        # alsa_device/playback_device 不放这里——它们有合法非空默认，做成
        # launch 参数会盖掉用户在 yaml 里的自定义，换设备请直接改 yaml。
        DeclareLaunchArgument('wake_word', default_value='乐乐',
                              description='唤醒词，空=听到指令即执行'),
        DeclareLaunchArgument('test_wav', default_value='',
                              description='离线自检 wav，空=实时麦克风'),
        Node(
            package='cerberus_voice_cpp',
            executable='voice_control_node',
            name='voice_control_node',
            output='screen',
            emulate_tty=True,
            parameters=[
                params_file,
                {
                    'wake_word': LaunchConfiguration('wake_word'),
                    'test_wav': LaunchConfiguration('test_wav'),
                },
            ],
        ),
    ])
