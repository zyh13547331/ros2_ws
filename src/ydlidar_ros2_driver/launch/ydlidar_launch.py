#!/usr/bin/python3
"""启动 YDLidar 生命周期节点；params_file 指定型号对应的参数 YAML。"""

# Copyright 2020, EAIBOT
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

import os


def _launch_setup(context):
    """在参数解析完成后才建节点，这样才能按需追加覆盖项。

    fixed_resolution / stamp_mode 是「后端配对参数」：建图后端一换，它们也必须跟着换，
    否则雷达数据本身就会变差（丢点、位姿超前半帧）。把它们做成 launch 参数，
    上层 mapping.launch.py 就能按 backend 自动传入，不用手改 yaml 再重新编译。
    留空表示不覆盖，沿用 params_file 里的值。
    """
    params = [LaunchConfiguration('params_file').perform(context)]

    overrides = {}
    fixed_res = LaunchConfiguration('fixed_resolution').perform(context).strip()
    stamp_mode = LaunchConfiguration('stamp_mode').perform(context).strip()
    if fixed_res:
        overrides['fixed_resolution'] = fixed_res.lower() in ('true', '1', 'yes')
    if stamp_mode:
        overrides['stamp_mode'] = stamp_mode
    if overrides:
        params.append(overrides)

    # respawn 必须有：雷达驱动在 turnOn 失败时会自己退出（见驱动里
    # start_scan_with_retry 的注释），而这个包里没有任何 lifecycle 管理器
    # 会去重新 configure/activate 它。没有 respawn 的话，雷达死一次就永久
    # 缺 /scan：栈仍然 active、相机底盘都正常，只有建图/导航静默失效，
    # 网页上只能看到一个不起眼的“雷达 —”。
    # respawn_delay=5 避免硬件真坏时把 CPU 打满（每 5s 重试一次）。
    return [LifecycleNode(package='ydlidar_ros2_driver',
                          executable='ydlidar_ros2_driver_node',
                          name='ydlidar_ros2_driver_node',
                          output='screen',
                          emulate_tty=True,
                          parameters=params,
                          namespace='/',
                          respawn=True,
                          respawn_delay=5.0,
                          )]


def generate_launch_description():
    share_dir = get_package_share_directory('ydlidar_ros2_driver')

    return LaunchDescription([
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(
                                  share_dir, 'params', 'X4.yaml'),
                              description='雷达型号参数文件路径'),
        DeclareLaunchArgument('fixed_resolution', default_value='',
                              description='覆盖固定角分辨率(true/false)；'
                                          '留空沿用 params_file'),
        DeclareLaunchArgument('stamp_mode', default_value='',
                              description='覆盖时间戳模式(start/center)；'
                                          '留空沿用 params_file'),
        OpaqueFunction(function=_launch_setup),
    ])
