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
  ros2 launch cerberus_task_cpp task.launch.py

  # 上电直接进入跟随
  ros2 launch cerberus_task_cpp task.launch.py mode:=follow

  # 运行中切换（不用重启）
  ros2 service call /cerberus/mode/set_mode cerberus_msgs/srv/SetMode \
    "{mode: follow}"
  ros2 service call /cerberus/mode/get_mode std_srvs/srv/Trigger "{}"
  ros2 topic echo /cerberus/mode/state
  ros2 topic echo /cerberus/task/status
"""

import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 已经写好的目标生成节点：mode -> (package, executable, node_name)
# follow_person 将检测目标送入 Nav2；Nav2 负责规划并发布速度。
# waypoint（语音/远程下发目标点）直接借用 Nav2（速度源 cmd_vel），没有独立任务节点；
# 以后补上任务节点只需在这个表里加一行，仲裁器和整机链路都不用动。
# 注：patrol 巡逻模式已随"商场导购"方向调整移除，历史见 Ai 分支。
# 每个模式一个实现：模式 -> (package, executable, node_name)。
# 全部 C++（follow_person 实测 52.7% -> 约 8% CPU）。Python 实现已归档到
# _archive/python_impl/，承载它们的 cerberus_task 包也已整个撤出 src。
MODE_NODES = {
    'follow': ('cerberus_follow_cpp', 'follow_person', 'follow_person'),
}

VALID_MODES = ('idle', 'follow', 'waypoint', 'estop', 'teleop')

# 这些模式节点常驻启动，不等 mode:= 命中。
# 原因：网页只能在运行中切模式（发 /cerberus/mode/set_mode），而 launch 的
# 模式节点只在启动时按 mode 创建，导致「切到 follow 却不跟随」——
# mode_manager 反复告警 cmd_vel_follow 没有发布者。
# follow_person 内部有 active_ 门控（on_mode: active_=(mode=="follow")，
# tick() 开头 !active_ 直接 return），常驻时模式不是 follow 就完全不动，
# 所以常驻不改变安全性，启动默认模式仍是 idle。
ALWAYS_ON_NODES = ('follow',)


def _follow_override(force_nav2):
    """生成 follow_person 的 use_nav2 覆盖文件。

    不能直接在 Node(parameters=[...]) 里塞嵌套 dict：launch_ros 会把 dict
    展平成字面键名 ``follow_person.ros__parameters.use_nav2``，ROS 当成
    一个不存在的参数忽略掉，于是 follow_force_nav2:=false 实际不生效、
    follow 仍然等 Nav2（表现为 cmd_vel_follow 恒为 0）。
    自己写一个只有节点专属段的 yaml，优先级确定高于 task_params.yaml。
    """
    fd, path = tempfile.mkstemp(prefix='follow_use_nav2_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(
            {'follow_person': {'ros__parameters': {
                'use_nav2': force_nav2}}}, f)
    return path


def _launch(context):
    """按命令行参数生成节点。

    用 OpaqueFunction 而不是 IfCondition：模式节点和模式名是一一对应的表，
    以后加 waypoint 等新模式节点只需改 MODE_NODES，不用在 LaunchDescription
    里堆一串条件判断。
    """
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    params_file = LaunchConfiguration('task_params').perform(context)
    start_nodes = LaunchConfiguration('start_mode_nodes').perform(
        context).strip().lower() in ('true', '1', 'yes')
    # 全局(true)/局部(false)跟随。覆盖 task_params.yaml 里的 use_nav2，
    # 保证与 bringup 是否强制起 Nav2 完全一致：否则 follow 会往没启动的
    # Nav2 发目标，跟随直接失效。
    force_nav2 = LaunchConfiguration('follow_force_nav2').perform(
        context).strip().lower() in ('true', '1', 'yes')
    actions = []

    if mode not in VALID_MODES:
        actions.append(LogInfo(msg=(
            f'[task][ERROR] mode:={mode} 无效，只支持 {"/".join(VALID_MODES)}，'
            f'仲裁器按 idle 启动（车不会动）')))
        mode = 'idle'

    # 仲裁器：唯一允许写底盘速度的地方
    actions.append(Node(
        package='cerberus_task_cpp',
        executable='mode_manager',
        name='mode_manager',
        # 【自愈】mode_manager 是 cmd_vel 的唯一出口，死了车就完全不能动。
        # 它重启后默认回到 initial_mode（通常 idle = 不出力），不会意外乱动。
        respawn=True,
        respawn_delay=2.0,
        parameters=[params_file, {'initial_mode': mode}],
        output='screen',
    ))

    if not start_nodes:
        actions.append(LogInfo(msg='task: start_mode_nodes:=false，只起仲裁器'))
        return actions

    # 当前模式对应的节点 + 常驻节点（去重）。启动模式不进 follow 时，
    # follow_person 照样起来待命，网页切模式立刻生效，不必重启整机。
    spawn = [m for m in dict.fromkeys([mode, *ALWAYS_ON_NODES])
             if m in MODE_NODES]
    for m in spawn:
        package, executable, name = MODE_NODES[m]
        node_params = [params_file]
        if name == 'follow_person':
            node_params.append(_follow_override(force_nav2))
        actions.append(Node(
            package=package,
            executable=executable,
            name=name,
            # 【自愈】follow_person 给 cmd_vel_follow 供速，死了就原地停
            # （mode_manager 的 source_timeout 会把速度源判超时）。
            # 重启后回到 Idle 待命，需要重新激活。
            respawn=True,
            respawn_delay=3.0,
            parameters=node_params,
            output='screen',
        ))
    if mode == 'waypoint':
        # 室外点到点没有独立调度器：Nav2 的 controller_server ->
        # velocity_smoother 发布 cmd_vel，仲裁器按当前模式转发该速度源。
        actions.append(LogInfo(msg=(
            f'task: 模式 {mode} 直接复用 Nav2（速度源 cmd_vel）。'
            f'请另开终端用 navigate_to_pose 下发目标点')))
    elif mode not in MODE_NODES:
        actions.append(LogInfo(msg=(
            f'task: 模式 {mode} 无对应任务节点，只起仲裁器'
            f'（常驻待命：{"/".join(ALWAYS_ON_NODES)}）')))

    # 常驻节点（ALWAYS_ON_NODES）在启动时就建好，运行时切模式只切仲裁器
    # 的转发源；不在常驻名单里的模式节点仍只在启动模式命中时创建。
    return actions


def generate_launch_description():
    task_dir = get_package_share_directory('cerberus_task_cpp')
    default_params = os.path.join(task_dir, 'config', 'task_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='idle',
            description='上电进入的模式：idle / follow / waypoint / estop。'
                        '默认 idle（不动），演示跟随用 mode:=follow'),
        DeclareLaunchArgument(
            'task_params', default_value=default_params,
            description='任务层参数文件'),
        DeclareLaunchArgument(
            'start_mode_nodes', default_value='true',
            description='是否启动当前模式对应的节点（false 则只起仲裁器）'),
        DeclareLaunchArgument(
            'follow_force_nav2', default_value='true',
            description='跟随走全局(Nav2)还是局部(P 控)。true=use_nav2 保持 '
                        'yaml 默认(true)；false=把 follow_person 的 use_nav2 '
                        '覆盖成 false，与 bringup 关闭 Nav2 的行为对齐'),
        OpaqueFunction(function=_launch),
    ])
