"""建图一键启动：分步上电，避免整机同时初始化导致电源带不动。

启动顺序（每步之间有延迟，可用 *_delay 调整）：
  1. URDF / TF   —— 必须最先，EKF 需要 base_footprint->imu_link
  2. 底盘驱动    —— 电流主要来源，单独给它一段稳定时间
  3. 雷达
  4. EKF         —— 轮速 + IMU 融合，发布 odom->base_footprint
  5. SLAM Toolbox
  6. RViz        —— 可选（无屏幕时默认 false）

用法：
  ros2 launch cerberus_mapping mapping.launch.py                 # 默认 cartographer
  ros2 launch cerberus_mapping mapping.launch.py backend:=slam_toolbox
  ros2 launch cerberus_mapping mapping.launch.py stagger:=false       # 同时启动
  ros2 launch cerberus_mapping mapping.launch.py chassis_delay:=8.0   # 加长等待
  ros2 launch cerberus_mapping mapping.launch.py use_ekf:=false       # 底盘自己发 TF
  ros2 launch cerberus_mapping mapping.launch.py rviz:=true

建图后端（一个参数就切，不用改 yaml / 不用重编驱动）：
  ros2 launch cerberus_mapping mapping.launch.py                       # 默认 cartographer
  ros2 launch cerberus_mapping mapping.launch.py backend:=slam_toolbox  # 切回 slam_toolbox

  backend 会连带自动设置两个「后端配对参数」：
    fixed_resolution : slam_toolbox=true，cartographer=false
    stamp_mode       : slam_toolbox=center，cartographer=start
  这两个值如果手动填反了，地图会明显变差（丢点 / 位姿超前半帧），所以不要单独改。

注意：
  * use_ekf:=true 时底盘自动以 publish_tf:=false 启动，避免同一对 TF 两个发布者；
    ekf_delay 必须早于 slam_delay，否则 SLAM 起来时没有 odom->base_footprint。
  * slam_only:=true 只启动 SLAM（bringup 等外部入口复用它时用这个开关）。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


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

    use_ekf = LaunchConfiguration('use_ekf')
    rviz = LaunchConfiguration('rviz')
    stagger = LaunchConfiguration('stagger')
    slam_only = LaunchConfiguration('slam_only')
    backend = LaunchConfiguration('backend')
    use_task = LaunchConfiguration('use_task')
    task_mode = LaunchConfiguration('task_mode')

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

    # use_task:=true 时底盘不再直接订 cmd_vel，改订 mode_manager 输出的
    # cmd_vel_mux，这样网页「人工接管」经 remote_bridge -> cmd_vel_teleop ->
    # mode_manager 才能落到底盘（与 bringup 同一套约定）。建图要能遥控就打开它。
    chassis_cmd_vel = PythonExpression([
        "'cmd_vel_mux' if '", use_task,
        "'.lower() in ('true', '1', 'yes') else 'cmd_vel'",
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

    # 任务层（mode_manager）：建图时打开它，网页「人工接管」才会把速度经
    # cmd_vel_teleop -> mode_manager -> cmd_vel_mux 落到底盘。初始模式由
    # task_mode 决定（建图遥控用 teleop，纯手推建图用 idle 即可）。
    # 只在完整栈（非 slam_only）且 use_task 为真时启动；slam_only 时
    # 底盘是外部起的，任务层也该由外部那套起，避免两进程抢 cmd_vel_mux。
    if task_dir:
        task = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(task_dir, 'launch', 'task.launch.py')),
            launch_arguments=[
                ('mode', task_mode),
                ('task_params',
                 os.path.join(task_dir, 'config', 'task_params.yaml')),
            ],
            condition=IfCondition(PythonExpression([
                "'true' if ('", full_stack, "' == 'true' and '", use_task,
                "'.lower() in ('true', '1', 'yes')) else 'false'",
            ])),
        )
    else:
        task = LogInfo(
            msg='mapping: cerberus_task_cpp 未安装，use_task 不生效；'
                '请 colcon build --packages-select cerberus_task_cpp',
            condition=IfCondition(PythonExpression([
                "'true' if '", use_task,
                "'.lower() in ('true', '1', 'yes') else 'false'",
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

    return LaunchDescription([
        DeclareLaunchArgument(
            'stagger', default_value='true',
            description='按延迟分步启动；false 表示全部同时启动'),
        DeclareLaunchArgument(
            'use_ekf', default_value='true',
            description='用 robot_localization 融合轮速+IMU 产生 odom TF'),
        DeclareLaunchArgument(
            'backend', default_value='cartographer',
            description='建图后端：cartographer（默认，带去运动畸变）或 slam_toolbox'),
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

        LogInfo(msg='mapping: URDF -> 底盘 -> 雷达 -> EKF -> SLAM（分步启动）'),
        description,
        TimerAction(period=delay('chassis_delay'), actions=[chassis]),
        TimerAction(period=delay('lidar_delay'), actions=[lidar]),
        TimerAction(period=delay('ekf_delay'), actions=[ekf]),
        TimerAction(period=delay('task_delay'), actions=[task]),
        TimerAction(period=delay('slam_delay'), actions=[slam, cartographer, cartographer_grid]),
        TimerAction(period=delay('rviz_delay'), actions=[rviz_node]),
    ])
