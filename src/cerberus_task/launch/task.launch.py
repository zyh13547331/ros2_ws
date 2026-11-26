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

# 已经写好的目标生成节点：mode -> (package, executable, node_name)
# follow_person 将检测目标送入 Nav2；Nav2 负责规划并发布速度。
# waypoint（语音/远程下发目标点）直接借用 Nav2（速度源 cmd_vel），没有独立任务节点；
# 以后补上任务节点只需在这个表里加一行，仲裁器和整机链路都不用动。
# 注：patrol 巡逻模式已随"商场导购"方向调整移除，历史见 Ai 分支。
# 同一个模式可以有多种实现，按 follow_impl 选。两套的节点名、话题名、
# 参数名完全一致，mode_manager / 网页 / 云端都无感。
# cpp = cerberus_follow_cpp/follow_person（实测 52.7% -> 约 8% CPU）
MODE_NODES = {
    'follow': {
        # python 版已归档到 _archive/python_impl/cerberus_task/，
        # 入口也已从 setup.py 摘掉 —— 保留这个键只为让 follow_impl:=python
        # 给出明确的「已归档」提示，而不是一个难懂的「找不到可执行」。
        'python': ('cerberus_task', 'follow_person', 'follow_person'),
        'cpp': ('cerberus_follow_cpp', 'follow_person', 'follow_person'),
    },
}

VALID_MODES = ('idle', 'follow', 'waypoint', 'estop', 'teleop')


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
    follow_impl = LaunchConfiguration('follow_impl').perform(
        context).strip().lower() or 'cpp'
    # 仲裁器自己也有两套实现。cpp 是 cerberus_task_cpp/mode_manager
    # （20Hz 空转 8.05% -> 1.55% CPU）；python 版留在 cerberus_task 包里
    # 作为对比基线，尚未归档。
    mode_impl = LaunchConfiguration('mode_impl').perform(
        context).strip().lower() or 'cpp'

    actions = []

    if mode not in VALID_MODES:
        actions.append(LogInfo(msg=(
            f'[task][ERROR] mode:={mode} 无效，只支持 {"/".join(VALID_MODES)}，'
            f'仲裁器按 idle 启动（车不会动）')))
        mode = 'idle'

    # 仲裁器：唯一允许写底盘速度的地方
    MODE_MANAGER_IMPL = {
        'cpp': ('cerberus_task_cpp', 'mode_manager'),
        'python': ('cerberus_task', 'mode_manager'),
    }
    if mode_impl not in MODE_MANAGER_IMPL:
        actions.append(LogInfo(msg=(
            f'[task][ERROR] mode_impl:={mode_impl} 无效，只支持 '
            f'{"/".join(MODE_MANAGER_IMPL)}，回退到 cpp')))
        mode_impl = 'cpp'
    mm_package, mm_executable = MODE_MANAGER_IMPL[mode_impl]
    actions.append(Node(
        package=mm_package,
        executable=mm_executable,
        name='mode_manager',
        parameters=[params_file, {'initial_mode': mode}],
        output='screen',
    ))

    if not start_nodes:
        actions.append(LogInfo(msg='task: start_mode_nodes:=false，只起仲裁器'))
        return actions

    if mode in MODE_NODES:
        variants = MODE_NODES[mode]
        if follow_impl not in variants:
            actions.append(LogInfo(msg=(
                f'[task][ERROR] follow_impl:={follow_impl} 无效，'
                f'只支持 {"/".join(variants)}，回退到 cpp')))
            follow_impl = 'cpp'
        package, executable, name = variants[follow_impl]
        if follow_impl == 'python':
            actions.append(LogInfo(msg=(
                '[task][WARN] follow_impl:=python 已归档，'
                '请用默认的 cpp（cerberus_follow_cpp）；'
                'Python 实现见 _archive/python_impl/cerberus_task/')))
        node_params = [params_file]
        if name == 'follow_person':
            # 字典参数排在 params_file 之后，优先级更高，覆盖 yaml 里的 use_nav2。
            node_params.append({'use_nav2': force_nav2})
        actions.append(Node(
            package=package,
            executable=executable,
            name=name,
            parameters=node_params,
            output='screen',
        ))
    elif mode == 'waypoint':
        # 室外点到点没有独立调度器：Nav2 的 controller_server ->
        # velocity_smoother 发布 cmd_vel，仲裁器按当前模式转发该速度源。
        actions.append(LogInfo(msg=(
            f'task: 模式 {mode} 直接复用 Nav2（速度源 cmd_vel）。'
            f'请另开终端用 navigate_to_pose 下发目标点')))
    else:
        actions.append(LogInfo(msg=(
            f'task: 模式 {mode} 无对应节点，只起仲裁器')))

    # 模式节点只在「启动时的模式」下创建：运行时切模式不会动态创建节点。
    return actions


def generate_launch_description():
    task_dir = get_package_share_directory('cerberus_task')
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
            'mode_impl', default_value='cpp',
            description='模式仲裁器实现：cpp（cerberus_task_cpp，默认）或 '
                        'python（cerberus_task，对比基线）。'
                        '两者节点名/话题名/参数名/服务名完全一致，切换无感。'),
        DeclareLaunchArgument(
            'follow_impl', default_value='cpp',
            description='跟随节点实现：cpp（cerberus_follow_cpp，默认）或 '
                        'python（cerberus_task，已归档、仅作对比基线）。'
                        '两者节点名/话题名/参数名完全一致，切换无感。'),
        DeclareLaunchArgument(
            'follow_force_nav2', default_value='true',
            description='跟随走全局(Nav2)还是局部(P 控)。true=use_nav2 保持 '
                        'yaml 默认(true)；false=把 follow_person 的 use_nav2 '
                        '覆盖成 false，与 bringup 关闭 Nav2 的行为对齐'),
        OpaqueFunction(function=_launch),
    ])
