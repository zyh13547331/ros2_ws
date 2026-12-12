"""使用本包参数启动 Nav2，并提供常用的生命周期选项。

两种用法：
  1. 在线 SLAM 模式（默认，map 为空）
       只起 Nav2 导航部分，map->odom 由 slam_toolbox 提供。
         ros2 launch cerberus_navigation navigation.launch.py

  2. 加载已保存地图做点到点导航（map 非空）
       额外起 map_server + amcl：map_server 发 /map，amcl 用 /scan 定位并发布
       map->odom。此时不能再有 slam_toolbox，否则两个节点抢 map->odom。
         ros2 launch cerberus_navigation navigation.launch.py \\
           map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1023.yaml
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    """包含 Nav2 导航启动文件，并传入本包的参数文件。"""
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    cerberus_dir = get_package_share_directory('cerberus_navigation')

    # 本车专用行为树（恢复动作的时长写在那份 XML 里，不在 yaml 里）。
    # 必须传绝对路径，所以用 RewrittenYaml 在运行时注入；
    # 同时要求 nav2_params.yaml 里存在 default_nav_to_pose_bt_xml 这个 key，
    # 因为 RewrittenYaml 只替换已存在的 key。
    bt_xml = os.path.join(
        cerberus_dir, 'behavior_trees', 'cerberus_navigate_to_pose.xml')

    params_file = RewrittenYaml(
        source_file=LaunchConfiguration('nav2_params'),
        root_key='',
        param_rewrites={
            'default_nav_to_pose_bt_xml': bt_xml,
        },
        convert_types=True,
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    map_yaml = LaunchConfiguration('map')
    use_respawn = LaunchConfiguration('use_respawn')

    # map 非空才起定位；空字符串表示走在线 SLAM（外层负责起 slam_toolbox）
    has_map = PythonExpression(["'", map_yaml, "' != ''"])

    # ------------------------------------------------------------------
    # 错峰：先起定位链（map_server + amcl），再起导航链。
    #
    # 起因是 2026-11-05 19:48 那次启动的真实日志：
    #   lc_manager : Configuring/Activating ... 一路正常到 Activating planner_server
    #   planner    : [global_costmap] Activating
    #                Timed out waiting for transform base_footprint -> map,
    #                tf error: Invalid frame ID "map" ... frame does not exist
    #                这一条每 0.5s 刷一次，连续 127 条、持续 63 秒
    #   lc_manager : Failed to change state for node: planner_server.
    #                Exception: planner_server/get_state service client:
    #                async_send_request failed
    #                Failed to bring up all requested nodes. Aborting bringup.
    #
    # 根因：map 坐标系是 amcl 发的，而 amcl 和 planner_server 在同一条
    # 串行 lifecycle 链上，两条 include 同时展开时 amcl 还排在 configure
    # 队列里，planner 已经进 activate 开始等 map。
    #
    # 关键：Costmap2DROS::activate() 里这个等待是
    #     while (rclcpp::ok() && !getRobotPose(pose)) { ...; sleep(500ms); }
    # 无限循环，Nav2 Humble **没有**暴露任何超时参数（已核对
    # libnav2_costmap_2d_core.so：只有 transform_tolerance，没有等待上限）。
    # 所以「把本层的延迟再加长」是唯一可靠的解法：让 map->odom 在 Nav2
    # 起来之前就已经存在，planner 一进 activate 就能拿到位姿。
    #
    # navigation_delay 默认 8s：amcl 从进程起来到发出第一条 map->odom
    # 实测 1~3s，高负载下最坏约 6s，8s 有 2 倍余量。
    # ------------------------------------------------------------------
    localization_delay = LaunchConfiguration('localization_delay')
    navigation_delay = LaunchConfiguration('navigation_delay')

    localization = TimerAction(
        period=localization_delay,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        nav2_bringup_dir, 'launch', 'localization_launch.py')
                ),
                condition=IfCondition(has_map),
                launch_arguments={
                    'namespace': '',
                    'map': map_yaml,
                    'use_sim_time': use_sim_time,
                    'autostart': autostart,
                    'params_file': params_file,
                    'use_respawn': use_respawn,
                }.items(),
            ),
        ],
    )

    navigation = TimerAction(
        period=navigation_delay,
        actions=[
            # 【2026-12-11】不再直接用 nav2_bringup/navigation_launch.py。
            # 它无条件起 7 个节点，其中 waypoint_follower 对本车是纯空转
            # （面板没有多点导航入口），实测 10.5% CPU。本包内的
            # navigation_servers.launch.py 逐行照抄上游的节点定义/remap/
            # lifecycle 顺序，只去掉这一个，需要多点导航时用
            # use_waypoint_follower:=true 起回来。
            #
            # 【2026-12-12】smoother_server 已起回来：行为树插入了 SmoothPath
            # 节点，不再空转。目的是消除「导航走弧线」—— NavFn 的折线路径
            # 直接喂给 DWB，每个拐角都要画弧切回切线。
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        cerberus_dir, 'launch', 'navigation_servers.launch.py')
                ),
                launch_arguments={
                    'namespace': '',
                    'use_sim_time': use_sim_time,
                    'autostart': autostart,
                    'params_file': params_file,
                    'use_respawn': use_respawn,
                    'use_waypoint_follower': LaunchConfiguration(
                        'use_waypoint_follower'),
                }.items()
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'nav2_params',
            default_value=os.path.join(
                cerberus_dir, 'config', 'nav2_params.yaml'),
            description='Nav2 参数文件。用滚动全局代价地图时换成 '
                        'config/nav2_params_rolling.yaml'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock'),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically activate Nav2 lifecycle nodes'),
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='已保存的地图 yaml 路径；给出则启动 map_server+amcl，'
                        '留空则依赖外部 SLAM 提供 map->odom'),
        DeclareLaunchArgument(
            'localization_delay',
            default_value='0.0',
            description='定位链（map_server + amcl）相对本文件的启动延迟(s)。'
                        '外层 bringup 已经用 navigation_delay 错开过一次，'
                        '所以这里默认不再额外等待'),
        DeclareLaunchArgument(
            'navigation_delay',
            default_value='8.0',
            description='导航链相对本文件的启动延迟(s)。必须晚于定位链，并'
                        '留出发 amcl 发布 map->odom 的时间，否则 planner_server '
                        '的 global_costmap 会永久阻塞在 activate'
                        '（Humble 没有该等待的超时参数）'),
        DeclareLaunchArgument(
            'use_respawn',
            default_value='true',
            description='Nav2 节点崩溃后自动重启。与 bond_timeout/'
                        'attempt_respawn_reconnection 配套使用'),
        DeclareLaunchArgument(
            'bond_timeout',
            default_value='15.0',
            description='lifecycle_manager 判定节点掉线的超时(s)。默认 5s 在'
                        '本车 3 核板上会把正常节点误判为死'),
        DeclareLaunchArgument(
            'bond_respawn_max_duration',
            default_value='30.0',
            description='节点 respawn 后等待重新建立 bond 的最长时间(s)'),
        DeclareLaunchArgument(
            'use_waypoint_follower', default_value='false',
            description='是否启动 Nav2 的 waypoint_follower（多点导航）。'
                        '默认 false：本车行为树不用它，面板也没有 nav.waypoints '
                        '入口，实测常驻 10.5% CPU。需要 remote_bridge 的 '
                        'nav.waypoints 命令时置 true'),

        # ---- lifecycle_manager 的掉线判定加固 ----
        # 必须放在**顶层**，不能塞进 GroupAction：GroupAction 收尾时会
        # PopLaunchConfigurations，把 SetParameter 写进 context 的
        # global_params 一起撤掉，而 include 出来的 Node 是在 GroupAction
        # 退出之后才 execute 的，那时已经读不到参数了
        # （实测：命令行里根本不出现 -p，只有 --params-file）。
        #
        # 为什么不用 params file：nav2_bringup 的 navigation_launch.py 和
        # localization_launch.py 里，lifecycle_manager 的 parameters 只写了
        # use_sim_time / autostart / node_names，**没有传 params_file**，
        # 所以在 nav2_params.yaml 里写 lifecycle_manager_navigation: 段
        # 是读不到的。只能走参数覆盖（Node 会把它展开成 -p name:=value）。
        #
        #   bond_timeout：节点多久不回心跳判定为死。默认 5s 在本车 3 核板上
        #     会误判 —— 启动尖峰时 load average 从 9 冲到 17，正常节点也会
        #     被短暂饿死（实测 map_server 的 change_state 回包 0.25s 就发不出去）。
        #   attempt_respawn_reconnection：掉线后先等 respawn 重连，而不是
        #     直接 shutdown；必须与 use_respawn:=true 配套。
        #   bond_respawn_max_duration：等待重连的上限。
        # 注意：这三条会跟着 global_params 传给本文件之后创建的所有节点，
        # 没声明它们的节点（controller_server 等）会直接忽略，无害。
        SetParameter(
            name='bond_timeout',
            value=ParameterValue(
                LaunchConfiguration('bond_timeout'), value_type=float),
        ),
        SetParameter(name='attempt_respawn_reconnection', value=True),
        SetParameter(
            name='bond_respawn_max_duration',
            value=ParameterValue(
                LaunchConfiguration('bond_respawn_max_duration'),
                value_type=float),
        ),
        localization,
        navigation,
    ])
