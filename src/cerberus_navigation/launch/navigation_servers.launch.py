"""精简版 Nav2 导航链：只起本车真正用到的 server。

为什么不直接用 nav2_bringup/navigation_launch.py
------------------------------------------------
它无条件起 7 个节点，其中对本车永远是空转的是：

  waypoint_follower    —— 只在 remote_bridge 的 nav.waypoints（多点导航）
                          命令到达时才被调用，而面板没有这个入口（只有
                          语音/远程 API 有）。实测常驻 10.5% CPU。
                          需要多点导航时用 use_waypoint_follower:=true 起回来。

（smoother_server 原本也被砍过，理由是对应的自研行为树里没有 SmoothPath
节点。2026-12-12 行为树插入了 SmoothPath 用来消除「导航走弧线」，
所以它 [重新] 成为必要节点，不再是可以删掉的那个。）

为什么不用 component_container（组件化）
--------------------------------------
理论上把 7 个进程合成 1 个能再省一大截进程基线，但 Humble 上：
  * component_container（单线程）：所有回调串在一个线程里，
    controller_server 的 6Hz 控制环和 costmap 的射线追踪会互相饱死，
    本车已经出现过 "Control loop missed" 和 tf2 锁序死锁，
    合并执行器会把这类问题放大成整链卡死。
  * component_container_isolated：每个回调切换独立线程，
    Humble 的 rclcpp 在这个模式下线程切换开销反而可能高于收益。
所以本文件坚持"一进程一节点"，只做减法不做合并。
（若要试组件化，改 use_composition 即可，见下。）

与 nav2_bringup 的逐行对应
--------------------------
节点参数、remap、lifecycle 顺序全部照抄
/opt/ros/humble/share/nav2_bringup/launch/navigation_launch.py，
只删掉 waypoint_follower 一个 Node 及其在 lifecycle_nodes 里的条目。
remap 规则必须一致：
  controller_server   cmd_vel -> cmd_vel_nav
  velocity_smoother   cmd_vel -> cmd_vel_nav, cmd_vel_smoothed -> cmd_vel
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')
    use_waypoint_follower = LaunchConfiguration('use_waypoint_follower')

    # remap 规则来自 nav2_bringup：把绝对 /tf 改成相对，让 namespace 生效。
    # 本车 namespace 是空串，等价于不 remap，但保持与上游一致以免以后加命名空间踩坑。
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    param_substitutions = {
        'use_sim_time': use_sim_time,
        'autostart': autostart}

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True),
        allow_substs=True)

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument(
            'params_file', default_value='',
            description='Nav2 参数文件（由上层 navigation.launch.py 传入）'),
        # 【自愈】默认改成 true：以前这里是 false，而 navigation.launch.py
        # 会显式传 use_respawn 覆盖它，所以整栈运行时其实是 true（容易误判）。
        # 改成 true 是为了单独跑本文件调试时也有自愈能力。
        DeclareLaunchArgument(
            'use_respawn', default_value='true',
            description='节点崩溃后自动重启（配合 lifecycle_manager 的 '
                        'attempt_respawn_reconnection 使用）'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument(
            'use_waypoint_follower', default_value='false',
            description='是否启动 waypoint_follower（多点导航）。'
                        '面板没有这个入口，只有 remote_bridge 的 '
                        'nav.waypoints 命令会用；默认不起以省 ~10.5% CPU。'),

        # UseRespawn=false 时才用 GroupAction 包一层；这里简化为直接列出。
        GroupAction(actions=[
            Node(
                package='nav2_controller',
                executable='controller_server',
                namespace=namespace,
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')]),
            Node(
                package='nav2_planner',
                executable='planner_server',
                namespace=namespace,
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings),
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                namespace=namespace,
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings),
            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                namespace=namespace,
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings),
            # 【2026-12-12 启用】路径平滑器。
            #
            # 之前为了省 CPU（实测常驻 11.8%）把它砍掉了，代价是：
            # NavFn 输出的是贴栅格折线（45°/90° 硬折），行为树又没有 SmoothPath
            # 节点，于是 DWB 只能追折线 —— 每个拐角都要用弧线切回切线，
            # 表现就是「导航走弧线」。起回 smoother 并在行为树插 SmoothPath 后，
            # 全局路径变成曲率连续的曲线，DWB 不再需要大弧度修正。
            #
            # 代价是 DWB 之前先磨一次路径。为省 CPU 做了两个约束：
            #   1) max_its 1000 -> 200（nav2_params.yaml 里已有说明）
            #   2) 行为树把 SmoothPath 放在 RateController(1Hz) 内部，
            #      每补算一次路径才平滑一次，不是每个控制周期都平滑。
            Node(
                package='nav2_smoother',
                executable='smoother_server',
                name='smoother_server',
                namespace=namespace,
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings),
            # 可选：多点导航。默认不起。
            Node(
                package='nav2_waypoint_follower',
                executable='waypoint_follower',
                name='waypoint_follower',
                namespace=namespace,
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
                condition=IfCondition(use_waypoint_follower)),
            Node(
                package='nav2_velocity_smoother',
                executable='velocity_smoother',
                namespace=namespace,
                name='velocity_smoother',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings + [
                    ('cmd_vel', 'cmd_vel_nav'),
                    ('cmd_vel_smoothed', 'cmd_vel')]),
            # lifecycle_manager 的 node_names 必须与实际启动的节点一致，
            # 否则它会一直等一个不存在的节点，autostart 永远不完成。
            # 这里用两组参数：with / without waypoint_follower。
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                namespace=namespace,
                output='screen',
                arguments=['--ros-args', '--log-level', log_level],
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'autostart': autostart,
                    'node_names': [
                        'controller_server',
                        'planner_server',
                        'smoother_server',
                        'behavior_server',
                        'bt_navigator',
                        'waypoint_follower',
                        'velocity_smoother',
                    ],
                }],
                condition=IfCondition(use_waypoint_follower)),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                namespace=namespace,
                output='screen',
                arguments=['--ros-args', '--log-level', log_level],
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'autostart': autostart,
                    'node_names': [
                        'controller_server',
                        'planner_server',
                        'smoother_server',
                        'behavior_server',
                        'bt_navigator',
                        'velocity_smoother',
                    ],
                }],
                condition=UnlessCondition(use_waypoint_follower)),
        ]),
    ])