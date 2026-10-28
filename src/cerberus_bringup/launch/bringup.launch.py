"""整机一键启动入口：只负责把车拉起来，**不建图**。

启动内容：URDF/TF -> 底盘 -> 雷达 -> 深度相机 -> EKF ->（可选）视觉 + 语义障碍
-> Nav2 + RViz

全部分步上电（整机同时上电电流峰值会把板子拉挂）。默认节奏：
  chassis 6s -> lidar 12s -> camera 16s -> ekf 18s -> vision 20s -> nav2 26s
  -> rviz 34s -> pose 38s
每个延迟都可用同名参数单独调；stagger:=false 可一次性全部置 0（仅排错用）。

职责划分：
  * 建图：`ros2 launch cerberus_mapping mapping.launch.py`（cartographer/slam_toolbox）
  * 用已存地图导航：本文件（默认就带 room_1025.yaml 定位）
  * 换地图：加 `map:=<xxx.yaml>`；不想导航：加 `use_navigation:=false`

因为本文件不再起 SLAM，map->odom 只可能由 amcl 发布，所以启动前会校验
map:= 指向的 yaml 是否存在：不存在就报错并跳过导航（不会静默卡在 unconfigured）。

常用用法：
  ros2 launch cerberus_bringup bringup.launch.py                 # 默认地图 + 定位
  ros2 launch cerberus_bringup bringup.launch.py use_navigation:=false
  ros2 launch cerberus_bringup bringup.launch.py \
      map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1023.yaml
  ros2 launch cerberus_bringup bringup.launch.py rviz:=true
  # 视觉 + 语义障碍（相机必须一起开，否则视觉收不到图）
  ros2 launch cerberus_bringup bringup.launch.py \
      use_vision:=true use_camera:=true
  # 只要相机原始数据（拍图/调参），不要检测
  ros2 launch cerberus_bringup bringup.launch.py \
      use_navigation:=false use_camera:=true

初始位姿：
  * 默认值写在 nav2_params.yaml（set_initial_pose: true + initial_pose 0,0,0），
    所以**什么参数都不给**就能直接定位，amcl 启动即发 map->odom。
  * 车没摆在原点/朝向不同时，用 initial_pose:="x,y,yaw" 手动覆盖（x/y 米，yaw 度，
    逆时针为正）。它在 Nav2 起来后自动发一次 /initialpose 覆盖默认值：
      ros2 launch cerberus_bringup bringup.launch.py \
          map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1025.yaml \
          initial_pose:="1.2,-0.5,90"
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetLaunchConfiguration,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

def generate_launch_description():
    desc_dir = get_package_share_directory('cerberus_description')
    chassis_dir = get_package_share_directory('cerberus_chassis')
    ydlidar_dir = get_package_share_directory('ydlidar_ros2_driver')
    mapping_dir = get_package_share_directory('cerberus_mapping')
    vision_dir = get_package_share_directory('cerberus_vision')
    navigation_dir = get_package_share_directory('cerberus_navigation')
    astra_dir = get_package_share_directory('astra_camera')

    # 默认地图。map_saver 默认写进源码树，而 colcon 会把 maps 一起装到 share，
    # 两处都可能比对方新，所以按「安装目录优先、源码目录兜底」选一个真实存在的。
    # 这样就不用每次命令行手打路径，也就没机会打错。
    _map_dirs = [
        os.path.join(mapping_dir, 'maps'),
        os.path.expanduser('~/ros2_ws/src/cerberus_mapping/maps'),
    ]
    _map_candidates = [os.path.join(d, 'room_1025.yaml') for d in _map_dirs]
    default_map = next(
        (p for p in _map_candidates if os.path.isfile(p)), _map_candidates[0])

    def available_maps():
        """列出两处地图目录里所有 yaml，供报错时提示可选值。"""
        found = []
        for d in _map_dirs:
            if os.path.isdir(d):
                found += [os.path.join(d, f) for f in sorted(os.listdir(d))
                          if f.endswith('.yaml')]
        return found
    # 分步上电：整机同时上电电流峰值太大，会把板子拉挂（实测会重启）。
    # 顺序与 mapping.launch.py 保持一致：
    #   URDF/TF -> 底盘 -> 雷达 -> EKF -> 视觉 -> Nav2 -> 初始位姿 -> RViz
    # stagger:=false 把所有延迟压成 0，等价于同时启动（仅用于排查）
    stagger = LaunchConfiguration('stagger')

    def delay(name):
        return PythonExpression([
            "0.0 if '", stagger,
            "'.lower() in ('false', '0', 'no') else ", LaunchConfiguration(name),
        ])

    # 机器人模型和 TF。
    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_dir, 'launch', 'description.launch.py')
        )
    )

    # use_ekf:=true 时底盘必须交出 odom->base_footprint，否则底盘 100Hz 的
    # 轮式 TF 和 EKF 30Hz 的融合 TF 会互相覆盖，表现为地图/点云持续抖动
    use_ekf = LaunchConfiguration('use_ekf')
    chassis_publish_tf = PythonExpression([
        "'false' if '", use_ekf, "'.lower() in ('true', '1', 'yes') else 'true'",
    ])

    # 显式传 params_file 是必须的：底盘和雷达的 launch 都声明了这个名字，
    # 而 launch 的 launch_configurations 是全局的、不隔离，
    # DeclareLaunchArgument 又只在“名字还没被设置”时才写默认值，
    # 不显式传的话雷达会读到底盘那份 yaml → 找不到自己的键 → 退回内置默认
    # （实测症状：cannot bind to [serial port:/dev/ydlidar] [baudrate:230400]）
    chassis = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(chassis_dir, 'launch', 'chassis_driver.launch.py')
        ),
        launch_arguments=[
            (
                'params_file',
                os.path.join(chassis_dir, 'config', 'params.yaml'),
            ),
            ('publish_tf', chassis_publish_tf),
        ],
    )

    # 底盘是电流大头，必须单独给它一段稳定时间，不能和雷达同时上电
    chassis_delayed = TimerAction(
        period=delay('chassis_delay'),
        actions=[chassis],
    )

    # EKF：轮速提供平移、IMU 提供航向，发布 odom->base_footprint。
    # 必须早于 SLAM 起来，否则 slam_toolbox 拿不到 odom 变换。
    # 依赖 description 的 base_footprint->imu_link 静态 TF，缺了会静默丢 IMU。
    ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(navigation_dir, 'launch', 'ekf.launch.py')
        ),
        condition=IfCondition(use_ekf),
    )

    ekf_delayed = TimerAction(
        period=delay('ekf_delay'),
        actions=[ekf],
    )

    # 建图后端。bringup 自己不启动 SLAM，但必须提前把「后端配对参数」
    # 传给雷达驱动：单独跑 mapping.launch.py slam_only:=true 时，雷达是由本文件
    # 拉起来的，那两份参数不会自动跟过去。
    #   fixed_resolution : slam_toolbox=true，cartographer=false
    #   stamp_mode       : slam_toolbox=center，cartographer=start
    backend = LaunchConfiguration('backend')

    # 雷达也显式传 params_file。用 X4.yaml：型号对应文件，
    # DTR 使能/单通道等本板修正都在里面
    ydlidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ydlidar_dir, 'launch', 'ydlidar_launch.py')
        ),
        launch_arguments=[
            ('params_file', os.path.join(ydlidar_dir, 'params', 'X4.yaml')),
            ('fixed_resolution', PythonExpression([
                "'true' if '", backend, "' == 'slam_toolbox' else 'false'",
            ])),
            ('stamp_mode', PythonExpression([
                "'center' if '", backend, "' == 'slam_toolbox' else 'start'",
            ])),
        ],
    )

    # 雷达电机启动瞬间也会拉一波电流，排在底盘之后
    lidar_delayed = TimerAction(
        period=delay('lidar_delay'),
        actions=[ydlidar],
    )

    # 深度相机（Orbbec Astra Pro Plus）。vision_node 已经改成订阅彩色流，
    # 不再自己开 /dev/video0（同一路 UVC 不能两边抢），所以要有图就必须起它。
    # 一个 astra_camera 进程同时供两边：
    #   彩色 -> /camera/color/image_raw + /camera/color/camera_info（vision_node 用）
    #   深度配准点云 -> /camera/depth_registered/points（semantic_projection 用；
    #   驱动内部名是 depth/color/points，launch 里 remap 成了 depth_registered）
    # 必须开 depth_registration：语义投影要用彩色相机内参把点云投回图像，
    # 没配准就拿到 /camera/depth/points（深度光学系），和彩色图有视差。
    # enable_point_cloud 关掉：只要对齐后的彩色点云，少算一份 30 万点的云。
    # 注意：彩色点云在驱动里是「无条件」生成的（connectCb 在构造时就订阅，
    # 不看有没有外部订阅者），每帧要逐点跑 307200 次 rgb 填充，是单线程 CPU
    # 开销，所以 depth_fps 单独降到 15：投影端本来就只跑 10Hz。
    use_camera = LaunchConfiguration('use_camera')
    camera = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(astra_dir, 'launch', 'astro_pro_plus.launch.xml')
        ),
        launch_arguments=[
            ('depth_registration', 'true'),
            ('enable_colored_point_cloud', 'true'),
            ('enable_point_cloud', 'false'),
            ('enable_ir', 'false'),
            ('color_fps', LaunchConfiguration('color_fps')),
            ('depth_fps', LaunchConfiguration('depth_fps')),
        ],
        condition=IfCondition(use_camera),
    )

    # 排在雷达之后、EKF 之前：USB 设备枚举比电机上电轻，但要留出 4s 左右
    # 让 UVC 开流并发出第一帧 camera_info，vision（20s）上去时才有图可订。
    camera_delayed = TimerAction(
        period=delay('camera_delay'),
        actions=[camera],
    )

    # 本文件不再建图：SLAM 已移到 cerberus_mapping/mapping.launch.py 单独启动。
    # 于是 map->odom 只有两个可能的来源：
    #   * 给了 map:= —— navigation.launch.py 会起 map_server + amcl，由 amcl 发布
    #   * 没给     —— 没人发布，Nav2 会一直等下去
    # 所以导航必须同时满足「use_navigation 为真」和「map 非空」两个条件。
    map_yaml = LaunchConfiguration('map')
    use_navigation = LaunchConfiguration('use_navigation')

    # 地图路径校验。踩过的坑：map:= 写错（把示例里的 ... 抄进去、~ 没展开）时，
    # map_server 在 configure 阶段就失败，lifecycle_manager_localization 会把 amcl
    # 一起留在 unconfigured，于是没人发 map->odom，Nav2 只会不停刷
    # "Invalid frame ID map ... frame does not exist"，根本看不出是路径错了。
    # 所以这里先查：文件不存在就明确报错 + 跳过导航，绝不静默卡住。
    def check_map(context):
        raw = LaunchConfiguration('map').perform(context).strip()
        if not raw:
            return []
        path = os.path.expanduser(raw)
        acts = []
        # 允许 map:=~/xxx —— map_server 自己不展开 ~，统一换成绝对路径
        if path != raw:
            acts.append(SetLaunchConfiguration('map', path))
        if os.path.isfile(path):
            acts.append(LogInfo(msg='bringup: 地图文件 -> ' + path))
            return acts
        acts.append(LogInfo(msg='\n'.join([
            '[bringup][ERROR] 地图文件不存在，本次跳过导航（其余部件照常启动）。',
            '  map:= 传入  : ' + raw,
            '  解析为      : ' + path,
            '  可用的地图  : ' + (', '.join(available_maps()) or '(无)'),
            '  正确写法示例: map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1025.yaml',
        ])))
        acts.append(SetLaunchConfiguration('use_navigation', 'false'))
        return acts

    nav_ok = PythonExpression([
        "'true' if ('", use_navigation, "'.lower() in ('true','1','yes'))"
        " and ('", map_yaml, "' != '') else 'false'",
    ])
    map_missing = PythonExpression([
        "'true' if ('", use_navigation, "'.lower() in ('true','1','yes'))"
        " and ('", map_yaml, "' == '') else 'false'",
    ])

    # initial_pose:="x,y,yaw" —— 可选的手动覆盖。默认值在 nav2_params.yaml 里
    # （set_initial_pose: true + 0,0,0），平时不用给；车没摆在原点时才需要。
    # yaw 用**度**，逆时针为正。给了就在 Nav2 起来后自动发一次 /initialpose。
    initial_pose = LaunchConfiguration('initial_pose')
    pose_ok = PythonExpression([
        "'true' if ('", initial_pose, "' != '')"
        " and ('", use_navigation, "'.lower() in ('true','1','yes'))"
        " and ('", map_yaml, "' != '') else 'false'",
    ])

    # Nav2 用 amcl 发布的 map->odom、底盘的 odom->base_footprint、
    # 雷达 /scan 和 chassis_driver 的 /cmd_vel 接口。
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(navigation_dir, 'launch', 'navigation.launch.py')
        ),
        condition=IfCondition(nav_ok),
        launch_arguments=[
            ('use_sim_time', 'false'),
            ('autostart', 'true'),
            # map 非空时 navigation 会额外起 map_server + amcl
            ('map', map_yaml),
        ],
    )

    navigation_delayed = TimerAction(
        period=delay('navigation_delay'),
        actions=[navigation],
    )

    set_pose = Node(
        package='cerberus_bringup',
        executable='set_initial_pose.py',
        name='set_initial_pose',
        output='screen',
        parameters=[{'pose': initial_pose}],
        condition=IfCondition(pose_ok),
    )

    # 必须晚于 Nav2 起来且 amcl 完成激活，否则发出去的位姿没订阅读者
    set_pose_delayed = TimerAction(period=delay('set_pose_delay'), actions=[set_pose])

    # 想导航却忘了给地图时，别静静地什么都不发生
    nav_warn = LogInfo(
        msg='bringup: 未提供 map:=<xxx.yaml>，Nav2 不会启动。'
            '现在既不建图也没有地图，就没有 map->odom。'
            '要导航请加 map:=...；只跑驱动请加 use_navigation:=false；'
            '要建图请用 ros2 launch cerberus_mapping mapping.launch.py',
        condition=IfCondition(map_missing),
    )

    # 视觉延迟启动；use_vision:=false 可关闭。
    # 直接 include cerberus_vision 自己的 launch，相机/模型等参数由该包自理。
    # vision 声明的是 model_path/camera_* 等名字，与底盘、雷达的 params_file 不冲突，
    # 所以不需要像 params_file 那样强制显式传值。
    # 注意：vision_node 不再自己开 /dev/video0，而是订阅深度相机的彩色流
    # （vision_params.yaml 里 use_camera: false + /camera/color/image_raw），
    # 所以需要同时 use_camera:=true（忘了会由下面的 camera_missing_warn 提醒）。
    use_vision = LaunchConfiguration('use_vision')
    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(vision_dir, 'launch', 'vision.launch.py')
        ),
        # 必须显式传 params_file！vision.launch.py 也声明了这个名字，而 launch 的
        # 配置是全局的、DeclareLaunchArgument 在名字已存在时不会写默认值，
        # 于是视觉会继承前面雷达传的 X4.yaml。
        # 实测症状：vision_node 的启动命令行变成
        #   --params-file .../ydlidar_ros2_driver/params/X4.yaml
        # 模型的 model_path/camera_* 全部缺失。
        launch_arguments=[
            ('params_file',
             os.path.join(vision_dir, 'config', 'vision_params.yaml')),
        ],
        condition=IfCondition(use_vision),
    )

    # 语义障碍投影：检测框 + 深度点云 -> /semantic_obstacles。
    # 与视觉同生共死：没有检测框就没有可投影的东西。
    # 单帧开销很小（限 10Hz，numpy 向量化），但只在需要时才启。
    projection = Node(
        package='cerberus_vision',
        executable='semantic_projection_node',
        name='semantic_projection',
        parameters=[
            os.path.join(vision_dir, 'config',
                         'semantic_projection_params.yaml'),
        ],
        output='screen',
        condition=IfCondition(use_vision),
    )

    vision_delayed = TimerAction(
        period=delay('vision_delay'),
        actions=[vision, projection],
    )

    # 视觉是常驻进程，运行中不用重启就能开关/调参（见 cerberus_vision/README）
    vision_ctl_hint = LogInfo(
        msg='bringup: 视觉运行中可热切 —— '
            'ros2 service call /cerberus/vision/set_vision '
            'cerberus_msgs/srv/SetVision "{enabled: false}"  '
            '或 ros2 param set /cerberus_vision vision_enabled false',
        condition=IfCondition(use_vision),
    )

    # 视觉默认不启动，别让人以为“检测坏了”
    vision_warn = LogInfo(
        msg='bringup: use_vision:=false，视觉未启动（/cerberus/detections 无输出）。'
            '需要检测时加 use_vision:=true；已启动想临时关掉可用 '
            'ros2 param set /cerberus_vision vision_enabled false',
        condition=IfCondition(PythonExpression([
            "'true' if '", use_vision, "'.lower() not in ('true','1','yes') else 'false'",
        ])),
    )

    # 开了视觉却没开相机 —— 视觉只会安静地等图，不报错，最难查
    camera_missing_warn = LogInfo(
        msg='bringup: use_vision:=true 但 use_camera:=false。'
            'vision_node 订阅的是深度相机的彩色流 /camera/color/image_raw，'
            '相机不在本文件启动就不会有 /cerberus/detections。'
            '请加 use_camera:=true；若相机已在别的终端起动（必须带 '
            'depth_registration 且发布彩色点云），可忽略本提示。',
        condition=IfCondition(PythonExpression([
            "'true' if ('", use_vision, "'.lower() in ('true','1','yes') and '",
            use_camera, "'.lower() not in ('true','1','yes')) else 'false'",
        ])),
    )

    # RViz 最后启动并加载建图配置。
    # 必须带 -d：rviz2 默认配置里没有 Map 显示项，看不到地图。
    # mapping.rviz 的 Map 显示项 Durability 是 Transient Local，
    # 才能收到 slam_toolbox latch 的 /map
    # rviz 在本文件里统一声明，description include 会继承同一个值，
    # 避免出现“上层要求 false、模型自己又开一个”的情况
    rviz = Node(
        package= 'rviz2',
        executable= 'rviz2',
        arguments=['-d', os.path.join(mapping_dir, 'rviz', 'mapping.rviz')],
        output = 'screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    rviz_delayed = TimerAction(
        period=delay('rviz_delay'),
        actions=[rviz],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_vision', default_value='false',
            description='是否随整机启动视觉节点 (cerberus_vision)。'
                        '默认 false：板子只有 3 核，视觉是最大单体消耗（~30% CPU），'
                        '纯导航用不到；需要检测结果时加 use_vision:=true'),
        DeclareLaunchArgument(
            'use_camera', default_value='false',
            description='是否随整机启动深度相机 (astra_camera)。'
                        'vision_node 订阅它的彩色流，所以开视觉时必须同时开它；'
                        '也可单独开它（use_vision:=false）只看彩色/深度图'),
        DeclareLaunchArgument(
            'color_fps', default_value='30',
            description='彩色帧率（vision_node 的输入）。3 核上相机+推理吃力时'
                        '降到 15'),
        DeclareLaunchArgument(
            'depth_fps', default_value='15',
            description='深度帧率（决定 /camera/depth_registered/points 的频率）。'
                        '彩色点云是驱动里逐点 CPU 循环算的，只给 10Hz 的语义'
                        '投影用时没必要开 30；需跟彩色对齐做其他处理时改 30'),
        DeclareLaunchArgument(
            'use_navigation', default_value='true',
            description='是否随整机启动 Nav2 导航 (cerberus_navigation)'),
        DeclareLaunchArgument(
            'use_ekf', default_value='true',
            description='是否随整机启动 EKF（轮速+IMU 生成 odom TF）'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='是否启动 rviz2（无显示器时保持 false）'),
        DeclareLaunchArgument(
            'map', default_value=default_map,
            description='已保存地图的 yaml 路径。给出则启动 map_server+amcl '
                        '做定位导航；留空则导航不启动（本文件不再建图）。'
                        '默认用 room_1025.yaml；路径不存在会报错并跳过导航'),
        DeclareLaunchArgument(
            'backend', default_value='cartographer',
            description='建图后端的名称，仅用于预置雷达配对参数'
                        '（cartographer / slam_toolbox）。本文件不启动 SLAM'),
        DeclareLaunchArgument(
            'initial_pose', default_value='',
            description='导航的初始位姿，格式 "x,y,yaw"（米, 米, 度，逆时针为正）。'
                        '留空则不自动定位，需手动发 /initialpose'),

        # ---- 分步上电的延迟（秒），彼此必须递增且留足间隔 ----
        # 默认节奏：底盘6 -> 雷达12 -> 相机16 -> EKF18 -> 视觉20 -> Nav2?26
        #           -> RViz34 -> 位姿38
        DeclareLaunchArgument(
            'stagger', default_value='true',
            description='分步上电；false 表示所有延迟压成 0（排查用，会拉大电流）'),
        DeclareLaunchArgument(
            'chassis_delay', default_value='6.0',
            description='底盘启动延迟(s)，电流最大的部件'),
        DeclareLaunchArgument(
            'lidar_delay', default_value='12.0',
            description='雷达启动延迟(s)，电机启动也拉电流'),
        DeclareLaunchArgument(
            'camera_delay', default_value='16.0',
            description='深度相机启动延迟(s)，需早于 vision_delay 且留约 4s '
                        '给 UVC 开流、发第一帧 camera_info'),
        DeclareLaunchArgument(
            'ekf_delay', default_value='18.0',
            description='EKF 启动延迟(s)，需晚于底盘和雷达'),
        DeclareLaunchArgument(
            'vision_delay', default_value='20.0',
            description='视觉启动延迟(s)，相机+NPU 初始化吃电流'),
        DeclareLaunchArgument(
            'navigation_delay', default_value='26.0',
            description='Nav2 启动延迟(s)，需晚于 EKF 和雷达'),
        DeclareLaunchArgument(
            'rviz_delay', default_value='34.0',
            description='RViz 启动延迟(s)，纯显示但 CPU 占用高'),
        DeclareLaunchArgument(
            'set_pose_delay', default_value='38.0',
            description='自动发初始位姿的延迟(s)，仅当给了 initial_pose 时生效；'
                        '必须晚于 navigation_delay 且留出 amcl 激活时间（约 8~12s）'),

        # 必须排在所有 DeclareLaunchArgument 之后、任何 include 之前：
        # 它可能改写 use_navigation，后端都靠这个条件决定起不起 Nav2
        OpaqueFunction(function=check_map),

        description,
        chassis_delayed,
        lidar_delayed,

        camera_delayed,
        ekf_delayed,
        vision_delayed,
        vision_ctl_hint,
        vision_warn,
        camera_missing_warn,

        nav_warn,
        navigation_delayed,
        set_pose_delayed,

        rviz_delayed,
    ])
