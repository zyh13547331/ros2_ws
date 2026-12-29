"""建图一键启动：分步上电，避免整机同时初始化导致电源带不动。

启动顺序（每步之间有延迟，可用 *_delay 调整）：
  1. URDF / TF   —— 必须最先，EKF 需要 base_footprint->imu_link
  2. 底盘驱动    —— 电流主要来源，单独给它一段稳定时间
  3. 雷达
  4. EKF         —— 轮速 + IMU 融合，发布 odom->base_footprint
  5. SLAM Toolbox
  6. RViz        —— 可选（无屏幕时默认 false）

用法：
  ros2 launch cerberus_mapping mapping.launch.py                 # 默认 slam_toolbox
  ros2 launch cerberus_mapping mapping.launch.py backend:=cartographer
  ros2 launch cerberus_mapping mapping.launch.py stagger:=false       # 同时启动
  ros2 launch cerberus_mapping mapping.launch.py chassis_delay:=8.0   # 加长等待
  ros2 launch cerberus_mapping mapping.launch.py use_ekf:=false       # 底盘自己发 TF
  ros2 launch cerberus_mapping mapping.launch.py rviz:=true

自主探索建图（frontier 探索，车自己走、自己建图，探完原地等保存）：
  ros2 launch cerberus_mapping mapping.launch.py backend:=slam_toolbox explore:=true

  explore:=true 隐含三件事，不用再手动传：use_task:=true、task_mode:=waypoint、
  use_nav:=true（额外拉起 Nav2 在线 SLAM 模式，map:='' 由 slam 发 map->odom）。
  必须配 backend:=slam_toolbox：cartographer_ros 在本机没装，而且探索要靠
  slam 的 /map 给 Nav2 的 global_costmap 用。

建图后端（一个参数就切，不用改 yaml / 不用重编驱动）：
  ros2 launch cerberus_mapping mapping.launch.py                       # 默认 slam_toolbox
  ros2 launch cerberus_mapping mapping.launch.py backend:=cartographer  # 需已安装 cartographer_ros

  backend 会连带自动设置两个「后端配对参数」：
    fixed_resolution : slam_toolbox=true，cartographer=false
    stamp_mode       : slam_toolbox=center，cartographer=start
  这两个值如果手动填反了，地图会明显变差（丢点 / 位姿超前半帧），所以不要单独改。

注意：
  * use_ekf:=true 时底盘自动以 publish_tf:=false 启动，避免同一对 TF 两个发布者；
    ekf_delay 必须早于 slam_delay，否则 SLAM 起来时没有 odom->base_footprint。
  * explore:=true 时 nav_delay 必须晚于 slam_delay（默认 30 vs 24），
    explore_delay 还要再晚于 Nav2 真正 active（默认 44）。Nav2 的 global_costmap
    在 activate 时无限等 map 坐标系，Humble 没有超时参数，起早了一定卡死。
  * slam_only:=true 只启动 SLAM（bringup 等外部入口复用它时用这个开关）。
"""

import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _monitor_defaults():
    """从 monitor_params.yaml 读 broker/设备默认值。

    不能写死也不能留空串：父 launch 声明的同名参数会进全局 context，
    子 launch 读到空串会把 monitor.launch.py 的默认值覆盖掉
    （broker_port 转 int 直接炸）。所以这里必须给出真值。
    """
    fallback = {
        'broker_host': '127.0.0.1',
        'broker_port': '1883',
        'device_id': 'cerberus_01',
        'mqtt_topic_prefix': 'cerberus',
    }
    try:
        share = get_package_share_directory('cerberus_monitor_cpp')
        path = os.path.join(share, 'config', 'monitor_params.yaml')
        with open(path, 'r', encoding='utf-8') as handle:
            data = yaml.safe_load(handle) or {}
        params = (data.get('cerberus_monitor') or {}).get('ros__parameters') or {}
    except Exception:                      # noqa: BLE001 - 包没装/文件缺失
        return fallback
    return {key: str(params.get(key, value))
            for key, value in fallback.items()}


def _include(package, launch_file, arguments, condition=None):
    share = get_package_share_directory(package)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', launch_file)),
        launch_arguments=arguments.items(),
        condition=condition,
    )


def generate_launch_description():
    desc_dir = get_package_share_directory('cerberus_description')
    chassis_dir = get_package_share_directory('cerberus_chassis_cpp')
    ydlidar_dir = get_package_share_directory('ydlidar_ros2_driver')
    mapping_dir = get_package_share_directory('cerberus_mapping')
    nav_dir = get_package_share_directory('cerberus_navigation')
    # cerberus_task_cpp 可选：没编译时不能把建图一起搞挂（与 bringup 同一套容错）。
    try:
        task_dir = get_package_share_directory('cerberus_task_cpp')
    except Exception:                      # noqa: BLE001 - 包没装
        task_dir = ''
    # cerberus_explore_cpp 同理：没编译时 explore:=true 只打一条提示，不影响普通建图。
    try:
        explore_dir = get_package_share_directory('cerberus_explore_cpp')
    except Exception:                      # noqa: BLE001 - 包没装
        explore_dir = ''

    use_ekf = LaunchConfiguration('use_ekf')
    rviz = LaunchConfiguration('rviz')
    stagger = LaunchConfiguration('stagger')
    slam_only = LaunchConfiguration('slam_only')
    backend = LaunchConfiguration('backend')
    use_task = LaunchConfiguration('use_task')
    task_mode = LaunchConfiguration('task_mode')
    use_nav = LaunchConfiguration('use_nav')
    explore = LaunchConfiguration('explore')
    with_monitor = LaunchConfiguration('with_monitor')
    with_bridge = LaunchConfiguration('with_bridge')
    web_video = LaunchConfiguration('web_video')

    # stagger:=false 时把所有延迟压成 0，等价于“同时启动”
    def delay(name):
        return PythonExpression([
            "0.0 if '", stagger,
            "'.lower() in ('false', '0', 'no') else ", LaunchConfiguration(name),
        ])

    # use_ekf:=true 时底盘必须交出 TF
    chassis_publish_tf = PythonExpression([
        "'false' if '", use_ekf, "'.lower() == 'true' else 'true'",
    ])
    # 宽限期要同时覆盖：分步延迟差 + 雷达自身启动耗时（实测 4.6s）+ 余量。
    # 旧式 +2.0 太短，会把正常启动误判成雷达失流并锁存急停（详见
    # cerberus_bringup_cpp/launch/bringup.launch.py 同段的说明）。
    lidar_startup_grace = PythonExpression([
        "max(20.0, float('", LaunchConfiguration('lidar_delay'),
        "') - float('", LaunchConfiguration('chassis_delay'),
        "') + 10.0) if '", stagger,
        "'.lower() in ('true', '1', 'yes') else 25.0",
    ])

    # use_task:=true 时底盘不再直接订 cmd_vel，改订 mode_manager 输出的
    # cmd_vel_mux，这样网页「人工接管」经 remote_bridge -> cmd_vel_teleop ->
    # mode_manager 才能落到底盘（与 bringup 同一套约定）。建图要能遥控就打开它。
    # explore:=true 也走这条路（自主探索时 Nav2 的速度同样要经仲裁器）。
    is_true = "'.lower() in ('true', '1', 'yes')"

    chassis_cmd_vel = PythonExpression([
        "'cmd_vel_mux' if ('", use_task, is_true, " or '", explore, is_true,
        ") else 'cmd_vel'",
    ])

    # explore:=true 隐含 use_task:=true + task_mode:=waypoint + use_nav:=true：
    # 自主探索必须由 Nav2 出速度、由任务层的 waypoint 模式转发，少一项车就不动。
    want_task = PythonExpression([
        "'true' if ('", use_task, is_true, " or '", explore, is_true,
        ") else 'false'",
    ])
    want_nav = PythonExpression([
        "'true' if ('", use_nav, is_true, " or '", explore, is_true,
        ") else 'false'",
    ])
    want_explore = PythonExpression([
        "'true' if '", explore, is_true, " else 'false'",
    ])
    effective_task_mode = PythonExpression([
        "'waypoint' if '", explore, is_true, " else '", task_mode, "'",
    ])

    # slam_only:=true 时跳过 URDF/底盘/雷达/EKF
    full_stack = PythonExpression([
        "'false' if '", slam_only, "'.lower() in ('true', '1', 'yes') else 'true'",
    ])

    # params_file 必须显式传：底盘和雷达的 launch 都声明了同名参数，
    # 不显式传会让雷达读到底盘那份 yaml（症状：bind 到 /dev/ydlidar 失败）
    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_dir, 'launch', 'description.launch.py')
        ),
        condition=IfCondition(full_stack),
    )

    chassis = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(chassis_dir, 'launch', 'chassis_driver.launch.py')
        ),
        launch_arguments=[
            ('params_file', os.path.join(chassis_dir, 'config', 'params.yaml')),
            ('publish_tf', chassis_publish_tf),
            ('cmd_vel_topic', chassis_cmd_vel),
            ('lidar_watchdog_enabled', 'true'),
            ('lidar_startup_grace', lidar_startup_grace),
        ],
        condition=IfCondition(full_stack),
    )

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ydlidar_dir, 'launch', 'ydlidar_launch.py')
        ),
        launch_arguments=[
            ('params_file', os.path.join(ydlidar_dir, 'params', 'X4.yaml')),
            # 下面两个是「后端配对参数」，必须跟着 backend 一起变，否则雷达数据本身就是丢的：
            #   fixed_resolution —— slam_toolbox 要求 true（它按 angle_increment 反推点数
            #       并校验，false 时每帧重算的增量会跳，刷
            #       "contains 615 range readings, expected 613" 并逐帧抖动）；
            #       cartographer 要求 false（它每帧自己读角度范围，强制固定点数会丢点，
            #       日志 "Real points 621 > fixed points 620"）。
            #   stamp_mode —— slam_toolbox 用 center（整帧当一个刚体，用起始时刻等于
            #       让位姿超前半帧，转动时叠出重影）；cartographer 用 start
            #       （它靠 time_increment 逐点反推时间，改成 center 会让后半帧点落在未来）。
            ('fixed_resolution', PythonExpression([
                "'true' if '", backend, "' == 'slam_toolbox' else 'false'",
            ])),
            ('stamp_mode', PythonExpression([
                "'center' if '", backend, "' == 'slam_toolbox' else 'start'",
            ])),
        ],
        condition=IfCondition(full_stack),
    )

    ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_dir, 'launch', 'ekf.launch.py')
        ),
        condition=IfCondition(PythonExpression([
            "'true' if ('", full_stack, "' == 'true' and '", use_ekf,
            "'.lower() == 'true') else 'false'",
        ])),
    )

    # Nav2（在线 SLAM 模式）。自主探索要靠它把 frontier 目标变成速度：
    # map 必须是空串，否则 navigation.launch.py 会额外起 map_server + amcl，
    # 和 slam_toolbox 抢 map->odom。
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_dir, 'launch', 'navigation.launch.py')
        ),
        launch_arguments=[
            ('use_sim_time', 'false'),
            ('autostart', 'true'),
            ('map', ''),
            ('nav2_params', os.path.join(nav_dir, 'config', 'nav2_params.yaml')),
            # 本层用 nav_delay 把整条导航链推到 slam 之后；这里的 8s 是
            # navigation.launch.py 自己的错峰（先定位链后导航链）。
            ('navigation_delay', '8.0'),
        ],
        condition=IfCondition(want_nav),
    )

    # 任务层（mode_manager）：建图时打开它，网页「人工接管」才会把速度经
    # cmd_vel_teleop -> mode_manager -> cmd_vel_mux 落到底盘。初始模式由
    # task_mode 决定（建图遥控用 teleop，纯手推建图用 idle 即可）。
    # 自主探索时强制 waypoint：那是 Nav2 速度的唯一入口。
    # 只在完整栈（非 slam_only）且 use_task（或 explore）为真时启动；slam_only
    # 时底盘是外部起的，任务层也该由外部那套起，避免两进程抢 cmd_vel_mux。
    if task_dir:
        task = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(task_dir, 'launch', 'task.launch.py')),
            launch_arguments=[
                ('mode', effective_task_mode),
                ('task_params',
                 os.path.join(task_dir, 'config', 'task_params.yaml')),
            ],
            condition=IfCondition(PythonExpression([
                "'true' if ('", full_stack, "' == 'true' and '", want_task,
                "' == 'true') else 'false'",
            ])),
        )
    else:
        task = LogInfo(
            msg='mapping: cerberus_task_cpp 未安装，use_task/explore 不生效；'
                '请 colcon build --packages-select cerberus_task_cpp',
            condition=IfCondition(PythonExpression([
                "'true' if ('", full_stack, "' == 'true' and '", want_task,
                "' == 'true') else 'false'",
            ])),
        )

    # 自主探索：上游 frontier_exploration_ros2 + 状态桥接。
    # 只发 NavigateToPose，不发 cmd_vel；真实算法参数在
    # cerberus_explore_cpp/config/explore_params.yaml。
    if explore_dir:
        explorer = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(explore_dir, 'launch', 'explore.launch.py')
            ),
            launch_arguments={'use_sim_time': 'false'}.items(),
            condition=IfCondition(PythonExpression([
                "'true' if ('", full_stack, "' == 'true' and '", want_explore,
                "' == 'true') else 'false'",
            ])),
        )
    else:
        explorer = LogInfo(
            msg='mapping: cerberus_explore_cpp 未安装，explore 不生效；'
                '请 colcon build --packages-select cerberus_explore_cpp',
            condition=IfCondition(PythonExpression([
                "'true' if '", want_explore, "' == 'true' else 'false'",
            ])),
        )

    # cartographer_ros 在本机没装，而且探索要靠 slam 的 /map 喂 Nav2 的
    # global_costmap。只提示、不偷偷改 backend：改了反而让人以为参数没生效。
    explore_backend_warn = LogInfo(
        msg='mapping: explore:=true 需要 backend:=slam_toolbox（cartographer 未安装，'
            '其 /map 也不适合给 Nav2 做全局代价地图）；本次仍按 backend 参数启动',
        condition=IfCondition(PythonExpression([
            "'true' if ('", want_explore, "' == 'true' and '", backend,
            "' != 'slam_toolbox') else 'false'",
        ])),
    )

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[
            os.path.join(mapping_dir, 'config', 'slam_params.yaml'),
            {'use_sim_time': False},
        ],
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", backend, "' == 'slam_toolbox'",
        ])),
    )

    # cartographer 2D：带 num_subdivisions_per_laser_scan，可以按 time_increment
    # 把一帧扫描拆成多片分别配位姿，真正补偿运动畸变（slam_toolbox 做不到）。
    cartographer = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': False}],
        arguments=[
            '-configuration_directory', os.path.join(mapping_dir, 'config'),
            '-configuration_basename', 'cerberus_2d.lua',
        ],
        # 注意这里喂的是 EKF 的 /odometry/filtered，不是底盘原始的 /odom：
        # 原始 /odom 的 yaw 是轮速差积分，履带原地转打滑严重；
        # EKF 那份已经融合了 IMU 航向。
        remappings=[('scan', '/scan'), ('odom', '/odometry/filtered')],
        condition=IfCondition(PythonExpression([
            "'", backend, "' == 'cartographer'",
        ])),
    )

    # cartographer 只算子图，/map 需要这个节点转成 OccupancyGrid
    cartographer_grid = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
        condition=IfCondition(PythonExpression([
            "'", backend, "' == 'cartographer'",
        ])),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(mapping_dir, 'rviz', 'mapping.rviz')],
        output='screen',
        condition=IfCondition(rviz),
    )

    # ---- 远程链路：网页「人工接管」要用它 ----
    # 网页的遥控链路是 网页 -> MQTT teleop.cmd -> remote_bridge -> cmd_vel_teleop
    # -> mode_manager(teleop) -> cmd_vel_mux -> 底盘。少任何一环车都不动，
    # 其中最容易被漏掉的就是 remote_bridge：建图栈原来只起任务层，遥控必哑。
    mqtt = _monitor_defaults()
    monitor = TimerAction(
        period=delay('monitor_delay'),
        actions=[_include(
            'cerberus_monitor_cpp', 'monitor.launch.py',
            {
                'with_monitor': with_monitor,
                'with_bridge': with_bridge,
                'broker_host': mqtt['broker_host'],
                'broker_port': mqtt['broker_port'],
                'device_id': mqtt['device_id'],
                'mqtt_topic_prefix': mqtt['mqtt_topic_prefix'],
                'teleop_topic': 'cmd_vel_teleop',
                'teleop_mode': 'teleop',
            },
            condition=IfCondition(with_monitor),
        )],
    )

    # 网页面板的视频源。相机被 OpenNI2 独占，只能由 mjpeg_relay 转 MJPEG。
    # 遥控没画面等于闭眼开车，所以建图栈也带上它。
    # 用 mjpeg_relay 而不是 web_video_server：后者忽略 fps 且帧会排队，
    # 带宽跟不上时延迟无上界；mjpeg_relay 每个连接只发最新帧。
    video = TimerAction(
        period=delay('monitor_delay'),
        actions=[Node(
            package='cerberus_video_cpp',
            executable='mjpeg_relay',
            name='mjpeg_relay',
            output='screen',
            parameters=[{
                'host': LaunchConfiguration('web_video_host'),
                'port': int(os.environ.get('WEB_VIDEO_PORT', '8090')),
                'topic': '/camera/color/image_raw',
                'fps': 10,
                'quality': 60,
            }],
            condition=IfCondition(web_video),
        )],
    )

    # 深度相机（Orbbec Astra Pro Plus）。建图只靠雷达，但网页遥控要看画面，
    # 所以默认也起相机；只要彩色流，点云和 IR 关掉省 CPU/USB 带宽。
    # 建图不需要语义投影，因此不开 enable_point_cloud。
    use_camera = LaunchConfiguration('use_camera')
    try:
        astra_dir = get_package_share_directory('astra_camera')
    except Exception:                      # noqa: BLE001 - 包没装
        astra_dir = ''
    if astra_dir:
        camera = IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                os.path.join(astra_dir, 'launch', 'astro_pro_plus.launch.xml')
            ),
            launch_arguments=[
                ('depth_registration', 'true'),
                ('enable_point_cloud', 'false'),
                ('enable_colored_point_cloud', 'false'),
                ('enable_ir', 'false'),
                # 相机 6 条外参是常量，驱动默认 10Hz 重发会占满 /tf 带宽；
                # <=0 时改走 StaticTransformBroadcaster 只发一次。
                ('tf_publish_rate', '0.0'),
            ],
            condition=IfCondition(use_camera),
        )
    else:
        camera = LogInfo(
            msg='mapping: astra_camera 未安装，use_camera 不生效（网页无画面）',
            condition=IfCondition(use_camera),
        )

    return LaunchDescription([
        DeclareLaunchArgument(
            'stagger', default_value='true',
            description='按延迟分步启动；false 表示全部同时启动'),
        DeclareLaunchArgument(
            'use_ekf', default_value='true',
            description='用 robot_localization 融合轮速+IMU 产生 odom TF'),
        DeclareLaunchArgument(
            'backend', default_value='slam_toolbox',
            description='建图后端：slam_toolbox（默认，本机已安装）或 cartographer（需已安装 cartographer_ros）'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='是否同时启动 RViz（需要可用的 GLX 显示）'),
        DeclareLaunchArgument(
            'slam_only', default_value='false',
            description='只启动 SLAM，不启动 URDF/底盘/雷达/EKF'),
        DeclareLaunchArgument(
            'chassis_delay', default_value='6.0',
            description='底盘相对 URDF 的延迟(s)，底盘是电流大头'),
        DeclareLaunchArgument(
            'lidar_delay', default_value='12.0',
            description='雷达启动延迟(s)'),
        DeclareLaunchArgument(
            'ekf_delay', default_value='18.0',
            description='EKF 启动延迟(s)，必须早于 slam_delay'),
        DeclareLaunchArgument(
            'slam_delay', default_value='24.0',
            description='SLAM 启动延迟(s)'),
        DeclareLaunchArgument(
            'rviz_delay', default_value='30.0',
            description='RViz 启动延迟(s)'),
        DeclareLaunchArgument(
            'use_task', default_value='false',
            description='启动任务层 mode_manager（网页人工接管建图需要 true，'
                        '底盘改订 cmd_vel_mux）'),
        DeclareLaunchArgument(
            'task_mode', default_value='idle',
            description='任务层初始模式；网页遥控建图用 teleop'),
        DeclareLaunchArgument(
            'task_delay', default_value='20.0',
            description='任务层启动延迟(s)，晚于底盘、早于 SLAM'),
        DeclareLaunchArgument(
            'use_nav',
            default_value='false',
            description='同时启动 Nav2（在线 SLAM 模式：map 留空，'
                        'map->odom 由 slam_toolbox 提供）'),
        DeclareLaunchArgument(
            'explore',
            default_value='false',
            description='自主探索建图（frontier）。隐含 use_task:=true、'
                        'task_mode:=waypoint、use_nav:=true'),
        DeclareLaunchArgument(
            'nav_delay',
            default_value='30.0',
            description='Nav2 相对 URDF 的延迟(s)，必须晚于 slam_delay'),
        DeclareLaunchArgument(
            'explore_delay',
            default_value='44.0',
            description='探索节点延迟(s)，必须晚于 Nav2 全部 active'),
        DeclareLaunchArgument(
            'with_monitor', default_value='true',
            description='启动 MQTT 监控链路（monitor_node + remote_bridge）。'
                        '网页要在建图时遥控就必须为 true'),
        DeclareLaunchArgument(
            'with_bridge', default_value='true',
            description='启动 remote_bridge（命令下行）。false 时只有遥测上行，'
                        '收不到任何遥控命令'),
        DeclareLaunchArgument(
            'monitor_delay', default_value='26.0',
            description='监控链路启动延迟(s)，晚于底盘/任务层'),
        DeclareLaunchArgument(
            'web_video', default_value='true',
            description='启动 mjpeg_relay（网页面板的低延迟 MJPEG 视频源）'),
        DeclareLaunchArgument(
            'web_video_host', default_value='127.0.0.1',
            description='mjpeg_relay 监听地址；仅可信网络需直连时才设为 0.0.0.0'),
        DeclareLaunchArgument(
            'use_camera', default_value='true',
            description='启动深度相机彩色流（网页遥控要看画面）；'
                        '只建图不遥控时可设 false 省 CPU'),
        DeclareLaunchArgument(
            'camera_delay', default_value='14.0',
            description='相机启动延迟(s)，晚于雷达、早于 EKF'),

        LogInfo(msg='mapping: URDF -> 底盘 -> 雷达 -> 相机 -> EKF -> SLAM（分步启动）'),
        description,
        TimerAction(period=delay('chassis_delay'), actions=[chassis]),
        TimerAction(period=delay('lidar_delay'), actions=[lidar]),
        TimerAction(period=delay('camera_delay'), actions=[camera]),
        TimerAction(period=delay('ekf_delay'), actions=[ekf]),
        TimerAction(period=delay('task_delay'), actions=[task]),
        TimerAction(period=delay('slam_delay'), actions=[slam, cartographer, cartographer_grid]),
        TimerAction(period=delay('nav_delay'), actions=[navigation]),
        TimerAction(period=delay('explore_delay'), actions=[explorer, explore_backend_warn]),
        TimerAction(period=delay('rviz_delay'), actions=[rviz_node]),
        monitor,
        video,
    ])
