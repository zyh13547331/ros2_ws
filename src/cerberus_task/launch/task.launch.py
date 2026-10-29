"""多功能任务层：模式仲裁器 + 各模式节点。

单独跑（不起整机）时的前提：
  1. 底盘、雷达、相机、视觉、Nav2 要在别的终端起着；
  2. **chassis_driver 的 cmd_vel 必须 remap 到 cmd_vel_mux**，
     否则仲裁器发的速度没人收，表现为"模式切了但车纹丝不动"。
     用 bringup 启动时加 use_task:=true 会自动处理这一层，
     单独跑本文件时手动给底盘加 remap：
       ros2 launch cerberus_chassis chassis_driver.launch.py \
         cmd_vel_topic:=cmd_vel_mux

常用命令：
  # 启动，跟随模式待命（idle）
  ros2 launch cerberus_task task.launch.py

  # 上电直接进入跟随
  ros2 launch cerberus_task task.launch.py mode:=follow

  # 运行中切换（不用重启）
  ros2 service call /cerberus/mode/set_mode cerberus_msgs/srv/SetMode \
    "{mode: follow}"
  ros2 service call /cerberus/mode/get_mode std_srvs/srv/Trigger "{}"
  ros2 topic echo /cerberus/mode/state
  ros2 topic echo /cerberus/task/status
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 已经写好的模式节点：mode -> (package, executable, node_name)
# patrol / waypoint 目前直接借用 Nav2（速度源 cmd_vel），没有独立节点；
# 以后补上只需在这个表里加一行，仲裁器和整机链路都不用动。
MODE_NODES = {
    'follow': ('cerberus_task', 'follow_person', 'follow_person'),
}

VALID_MODES = ('idle', 'follow', 'patrol', 'waypoint', 'estop')


def _launch(context):
    """按命令行参数生成节点。

    用 OpaqueFunction 而不是 IfCondition：模式节点和模式名是一一对应的表，
    以后加 patrol/waypoint 节点只需改 MODE_NODES，不用在 LaunchDescription
    里堆一串条件判断。
    """
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    params_file = LaunchConfiguration('task_params').perform(context)
    start_nodes = LaunchConfiguration('start_mode_nodes').perform(
        context).strip().lower() in ('true', '1', 'yes')

    actions = []

    if mode not in VALID_MODES:
        actions.append(LogInfo(msg=(
            f'[task][ERROR] mode:={mode} 无效，只支持 {"/".join(VALID_MODES)}，'
            f'仲裁器按 idle 启动（车不会动）')))
        mode = 'idle'

    # 仲裁器：唯一允许写底盘速度的地方
    actions.append(Node(
        package='cerberus_task',
        executable='mode_manager',
        name='mode_manager',
        parameters=[params_file, {'initial_mode': mode}],
        output='screen',
    ))

    if not start_nodes:
        actions.append(LogInfo(msg='task: start_mode_nodes:=false，只起仲裁器'))
        return actions

    if mode in MODE_NODES:
        package, executable, name = MODE_NODES[mode]
        actions.append(Node(
            package=package,
            executable=executable,
            name=name,
            parameters=[params_file],
            output='screen',
        ))
    elif mode in ('patrol', 'waypoint'):
        # Nav2 的 controller_server -> velocity_smoother 本来就发在 cmd_vel 上，
        # 仲裁器把这个话题当成本模式的速度源，所以这里不用再起节点。
        actions.append(LogInfo(msg=(
            f'task: 模式 {mode} 直接复用 Nav2（速度源 cmd_vel）。'
            f'请另开终端用 navigate_to_pose 下发目标点')))
    else:
        actions.append(LogInfo(msg=(
            f'task: 模式 {mode} 无对应节点，只起仲裁器')))

    # 为什么跟随节点只在 follow 模式下起：
    # 它订阅 4 个话题、20Hz 跑控制律，idle 时纯属白烧 CPU（3 核板子很敏感）。
    # 代价是切到 follow 时有约 1s 的节点启动时间，期间仲裁器因 source_timeout
    # 把车停住 —— 这正是想要的默认行为（宁可慢一秒，不要突然窜出去）。
    # 想做到"切模式零空窗"，改成无条件起 follow_person 即可。
    return actions


def generate_launch_description():
    task_dir = get_package_share_directory('cerberus_task')
    default_params = os.path.join(task_dir, 'config', 'task_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='idle',
            description='上电进入的模式：idle / follow / patrol / waypoint / estop。'
                        '默认 idle（不动），演示跟随用 mode:=follow'),
        DeclareLaunchArgument(
            'task_params', default_value=default_params,
            description='任务层参数文件'),
        DeclareLaunchArgument(
            'start_mode_nodes', default_value='true',
            description='是否启动当前模式对应的节点（false 则只起仲裁器）'),
        OpaqueFunction(function=_launch),
    ])
