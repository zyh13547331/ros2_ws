"""整机一键启动入口：只负责把车拉起来，**不建图**。

启动内容：URDF/TF -> 底盘 -> 雷达 -> 深度相机 -> EKF -> 视觉 + 语义障碍
-> slam_toolbox 定位（或 map_server+amcl）-> Nav2 + RViz
（视觉/相机默认启动，可用 use_vision:=false 关掉省 CPU）

全部分步上电（整机同时上电电流峰值会把板子拉挂）。默认节奏：
  chassis 6s -> lidar 12s -> camera 16s -> ekf 18s -> vision 20s -> slam 22s
  -> nav2 26s -> rviz 34s -> pose 38s
每个延迟都可用同名参数单独调；stagger:=false 可一次性全部置 0（仅排错用）。

职责划分：
  * 建图：`ros2 launch cerberus_mapping mapping.launch.py`（cartographer/slam_toolbox）
  * 定位导航：本文件
  * 换地图：amcl 用 `map:=<xxx.yaml>`，slam_toolbox 用 `slam_map:=<前缀>`
  * 不想导航：加 `use_navigation:=false`

定位后端由 `localization:=` 选，默认 slam_toolbox：
  * slam_toolbox —— localization_slam_toolbox_node 读 <前缀>.posegraph 做扫描匹配。
    同样 CPU 下比 amcl 稳，丢位姿能自己找回来。map->odom 由它发布，
    所以此时**不会**起 amcl（两个节点会抢 map->odom）。
  * amcl —— map_server 读 map.yaml + 粒子滤波。CPU 最低，但长走廊/对称场景易飘。

【全局地图为什么还要单独起 map_server】
  localization_slam_toolbox_node 的 /map 只渲染**当前位置附近**（它靠
  scan_buffer 里的近期扫描重建栅格，不是整个 posegraph）。而
  global_costmap.static_layer 订阅的就是 /map，于是全局代价地图只有一小块，
  远处目标点落在图外 = NO_INFORMATION，配合 track_unknown_space:true +
  allow_unknown:false 就是“有些点发下去车不动、全局地图看不见”。
  所以 slam_toolbox 分支会额外起一个只发图的 map_server 到 /map，
  并把 slam 自己的局部图 remap 到 /slam_toolbox/map（想看局部可以加这个显示）。

  这份全局图必须和 posegraph 是**同一次建图**产生的，否则两者坐标系不一致，
  全局图和激光扫描会错位。默认取 <slam_map>.yaml，也可用 global_map:= 指定。

两种后端吃的地图格式不同，**不能混用**：
  slam_toolbox 只认它自己序列化的 .posegraph + .data；
  cartographer 的 .pbstream、map_saver 的 .pgm/.yaml 它都读不了。
  slam_map 指向的 posegraph 缺文件时不会静默失败：打 WARN 并自动回退 amcl，
  所以默认配置即使没生成过 posegraph 也照样能导航。

常用用法：
  ros2 launch cerberus_bringup_cpp bringup.launch.py                 # 默认：slam_toolbox 定位
  ros2 launch cerberus_bringup_cpp bringup.launch.py use_navigation:=false
  # 用 amcl（需要 .yaml 地图）
  ros2 launch cerberus_bringup_cpp bringup.launch.py localization:=amcl \
      map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1025.yaml
  # 用 slam_toolbox（需要 .posegraph，路径不带扩展名）
  ros2 launch cerberus_bringup_cpp bringup.launch.py \
      slam_map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1028
  ros2 launch cerberus_bringup_cpp bringup.launch.py rviz:=true
  # 默认已带相机 + 视觉 + 语义障碍；纯导航（省 ~30% CPU）时关掉：
  ros2 launch cerberus_bringup_cpp bringup.launch.py \
      use_vision:=false use_camera:=false
  # 相机在别的终端起、只要视觉：
  ros2 launch cerberus_bringup_cpp bringup.launch.py use_camera:=false

初始位姿：
  * amcl：默认值写在 nav2_params.yaml（set_initial_pose: true + 0,0,0），
    什么参数都不给就能直接定位。
  * slam_toolbox：不给就沿用 posegraph 里记录的最后一个位姿。
  * 两种模式都能用 initial_pose:="x,y,yaw" 覆盖（x/y 米，yaw 度，逆时针为正）。
    它在 Nav2 起来后自动发一次 /initialpose —— amcl 和 localization_slam_toolbox_node
    都订阅这个话题：
      ros2 launch cerberus_bringup_cpp bringup.launch.py \
          slam_map:=$HOME/ros2_ws/src/cerberus_mapping/maps/room_1028 \
          initial_pose:="1.2,-0.5,90"
  * 运行中重新定位：RViz 的 "2D Pose Estimate" 或重复发 /initialpose 即可。
"""

import os
from ament_index_python.packages import (
    get_package_share_directory,
    PackageNotFoundError,
)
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
    chassis_dir = get_package_share_directory('cerberus_chassis_cpp')
    ydlidar_dir = get_package_share_directory('ydlidar_ros2_driver')
    mapping_dir = get_package_share_directory('cerberus_mapping')
    # cerberus_vision_cpp 已移植到 X5 BPU（hbDNN + yolo11n.bin）。仍保留容错：
    # 包不存在时不能直接抛异常，否则 use_vision:=false 也一样起不来整机；
    # 找不到就把默认值置为 false，视觉相关的 launch/节点全部不启动。
    # 注意：必须校验 vision.launch.py 真实存在，不能只看包在不在——
    # 构建期占位目录里 ament 索引有包名但没有 launch 文件。
    try:
        _vision_dir = get_package_share_directory('cerberus_vision_cpp')
        vision_dir = (
            _vision_dir
            if os.path.exists(
                os.path.join(_vision_dir, 'launch', 'vision.launch.py'))
            else ''
        )
    except PackageNotFoundError:
        vision_dir = ''
    vision_available = bool(vision_dir)
    navigation_dir = get_package_share_directory('cerberus_navigation')
    # 【P3】astra_camera 不能顶层无条件取：缺包时即使 use_camera:=false
    # 整机也在 generate_launch_description 阶段直接抛 PackageNotFoundError。
    # 缺失时用空串占位并在 camera 节点处用 use_camera 条件门控（见 camera_ready_）。
    try:
        astra_dir = get_package_share_directory('astra_camera')
    except PackageNotFoundError:
        astra_dir = ''
    camera_available = bool(astra_dir) and os.path.exists(
        os.path.join(astra_dir, 'launch', 'astro_pro_plus.launch.xml'))

    # 默认地图。map_saver 默认写进源码树，而 colcon 会把 maps 一起装到 share，
    # 两处都可能比对方新，所以按「安装目录优先、源码目录兜底」选一个真实存在的。
    # 这样就不用每次命令行手打路径，也就没机会打错。
    _map_dirs = [
        os.path.join(mapping_dir, 'maps'),
        os.path.expanduser('~/ros2_ws/src/cerberus_mapping/maps'),
    ]

    def newest_complete(primary, companion):
        """找 primary+companion 都存在的、mtime 最新的前缀（不带扩展名）。

        为什么不再写死候选名：以前用 pick(['room_1025','room_1029','room_1028'])，
        这些文件一旦被删掉或改名，默认值就变成空串 —— amcl 分支直接 return，
        Nav2 静默不起，表现为「没有 map 坐标系」。改成扫目录取最新后，
        新建的图保存完立刻就会被选中，也不用每次来改代码加名字。

        断链软链接会因 os.path.isfile() 为假被自然排除。
        时间并列时取 dirs 里靠前的目录（安装目录优先、源码目录兜底）。
        """
        best = ''
        best_mt = -1.0
        for directory in _map_dirs:
            if not os.path.isdir(directory):
                continue
            for f in os.listdir(directory):
                if not f.endswith(primary):
                    continue
                base = os.path.join(directory, f[:-len(primary)])
                if not (os.path.isfile(base + primary)
                        and os.path.isfile(base + companion)):
                    continue
                try:
                    mt = os.path.getmtime(base + primary)
                except OSError:
                    continue
                if mt > best_mt:
                    best_mt = mt
                    best = base
        return best

    # 栅格图必须 yaml+pgm 齐套；位姿图必须 posegraph+data 齐套。
    # 注意 map 必须是【完整 yaml 路径】：map_server 的 yaml_filename
    # 不接受不带扩展名的前缀。
    _map_base = newest_complete('.yaml', '.pgm')
    default_map = (_map_base + '.yaml') if _map_base else ''

    def available_maps():
        """列出两处地图目录里所有 yaml，供报错时提示可选值。"""
        found = []
        for d in _map_dirs:
            if os.path.isdir(d):
                found += [os.path.join(d, f) for f in sorted(os.listdir(d))
                          if f.endswith('.yaml')]
        return found

    # slam_toolbox 的 posegraph 前缀（不带扩展名）。规则与 default_map 相同：
    # 挑最新的、且 .posegraph + .data 都在的那个（缺一个都加载不起来）。
    def _posegraph_prefixes():
        found = []
        for d in _map_dirs:
            if os.path.isdir(d):
                found += [os.path.join(d, f[:-len('.posegraph')])
                          for f in sorted(os.listdir(d))
                          if f.endswith('.posegraph')]
        return found

    default_slam_map = newest_complete('.posegraph', '.data')

    def available_posegraphs():
        """列出两处地图目录里所有 posegraph 前缀，供报错时提示可选值。"""
        return _posegraph_prefixes()

    # ---- 定位后端 ----
    # amcl         : map.yaml + map_server + amcl（粒子滤波，CPU 最低）
    # slam_toolbox : <前缀>.posegraph + localization_slam_toolbox_node（扫描匹配，
    #                同样 CPU 下更稳，丢位姿能自己找回来）
    localization = LaunchConfiguration('localization')
    slam_map = LaunchConfiguration('slam_map')
    # 与 posegraph 配套的【全局】栅格图（.yaml）。
    # slam_toolbox 在 localization 模式下只发布当前位置附近的 /map，
    # 而 global_costmap 的 static_layer 订的就是 /map —— 不加这份全局图的话，
    # 全局代价地图只有车周围一小块，远处目标点落在图外就规划失败。
    global_map = LaunchConfiguration('global_map')
    use_global_map = LaunchConfiguration('use_global_map')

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

    # 多功能任务层（跟随人 / 点到点）。默认关闭，保持现有链路完全不变。
    # 打开后底盘不再直接订 cmd_vel，而是订 mode_manager 输出的 cmd_vel_mux；
    # 模式节点只向 Nav2 提交目标，避免 Nav2 与跟随控制器争抢底盘速度。
    use_task = LaunchConfiguration('use_task')
    task_mode = LaunchConfiguration('task_mode')
    chassis_cmd_vel = PythonExpression([
        "'cmd_vel_mux' if '", use_task,
        "'.lower() in ('true', '1', 'yes') else 'cmd_vel'",
    ])
    # 【2026-12-13 修正】宽限期必须覆盖雷达【自身启动耗时）】，不能只算
    # 两个 TimerAction 的差。实测 YDLidar 从进程起到出首帧要 **4.6s**
    # （日志：Successed to start scan mode, Elapsed time 4565 ms），
    # 而默认 chassis_delay=5 / lidar_delay=10：
    #   底盘 t=5s 起，宽限期从【节点构造】就开始计时
    #   雷达 t=10s 起 + 4.6s 启动 → 首帧在 t≈14.6s
    #   旧式 max(1, 10-5+2)=7s → 必然在 7s 误判失流、锁存急停。
    # 现式：lidar_delay - chassis_delay + 雷达启动 + 余量，且下限 20s。
    # 宁可宽一点：宽限期过长的唯一代价是「雷达真坏了但晚几秒才停车」，
    # 而宽限期过短会直接把正常启动误杀成急停，车动不了。
    lidar_startup_grace = PythonExpression([
        "max(20.0, float('", LaunchConfiguration('lidar_delay'),
        "') - float('", LaunchConfiguration('chassis_delay'),
        "') + 10.0) if '", stagger,
        "'.lower() in ('true', '1', 'yes') else 25.0",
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
            ('cmd_vel_topic', chassis_cmd_vel),
            ('lidar_watchdog_enabled', LaunchConfiguration('use_lidar')),
            ('lidar_startup_grace', lidar_startup_grace),
            # 死区抖振：开启后 0~110mm/s 不再塔缩成 110，转角分辨率从
            # 1.04rad/s（6Hz 下 10°/步）提升到 0.26rad/s（约 2.5°/步）。
            # 不开的话目标在侧方/后方时车只能边走边转画大弧
            # （实测侧向 0.7m 目标实走 6.8m、横偏 2m）。
            ('wheel_dither_enabled', LaunchConfiguration('wheel_dither')),
        ],
    )

    # 底盘是电流大头，必须单独给它一段稳定时间，不能和雷达同时上电
    chassis_delayed = TimerAction(
        period=delay('chassis_delay'),
        actions=[chassis],
    )

    # 超声波 -> PointCloud2（2026-12-09）。
    #
    # 存在理由：深度相机是结构光，近距 <0.45m 有中心盲区（实测放 0.3m
    # 的杯子深度图完全看不到），雷达平面又在 22.2cm 高（car_v3）。这一段近距盲区
    # 只有超声波能覆盖 —— 实测底盘读到 0.240m，而深度图最近只有 0.94m。
    #
    # 为什么转点云：Nav2 的 ObstacleLayer 不直接吃 sensor_msgs/Range，
    # 而 local_costmap 的 PointCloud2 通路（scan/semantic/low_obs）已验证可用。
    #
    # 依赖底盘发布的 ultrasonic/{left,center,right} 与 description 的
    # ultrasonic_*_link TF，所以排在底盘之后启动。
    ultrasonic_cloud = Node(
        package='cerberus_chassis_cpp',
        executable='ultrasonic_cloud_node',
        name='ultrasonic_cloud',
        output='screen',
        emulate_tty=True,
        # 【自愈】超声波点云是 cloud_layer 的输入源之一，节点死了只是少一路
        # 近距障碍，不会失控；但它是无状态纯转换，restart 成本极低。
        respawn=True,
        respawn_delay=2.0,
        parameters=[{
            'base_frame': 'base_footprint',
            'output_topic': '/ultrasonic_points',
            'arc_points': 5,
            'max_range': 1.5,
            'stale_timeout': 0.5,
            'point_z': 0.12,
            # 【2026-12-13 降载】10 -> 3Hz。
            # 这个点云源进 local_costmap（跑在 controller_server 单线程里），
            # 每帧都要做 ObservationBuffer::bufferCloud。而超声波只有 3 个
            # 探头、arc_points=5 展开约 15 个点 —— 用 10Hz 跑 15 个点是纯浪费。
            # 实测 controller 的控制周期被拖慢到 p50=0.318s（配置要求 0.167s）。
            # 超声波只补深度相机 0.45m 内的盲区，车速 0.2m/s 下 3Hz 足够
            # （3Hz 对应 3.3cm 位移间隔，远小于盲区半径）。
            'publish_hz': 3.0,
        }],
        condition=IfCondition(LaunchConfiguration('use_lidar')),
    )
    ultrasonic_delayed = TimerAction(
        period=delay('chassis_delay'),
        # 嵌套 +2s：delay() 返回 PythonExpression，不能直接和 float 相加
        # （会抛 unsupported operand type(s) for +: 'PythonExpression' and 'float'）。
        # 延时本身已经在 PythonExpression 里算好，这里再叠一层固定延时。
        actions=[TimerAction(period=2.0, actions=[ultrasonic_cloud])],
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

    # 建图后端。bringup 自己不建图，但必须提前把「后端配对参数」
    # 传给雷达驱动：单独跑 mapping.launch.py slam_only:=true 时，雷达是由本文件
    # 拉起来的，那两份参数不会自动跟过去。
    #   fixed_resolution : slam_toolbox=true，cartographer=false
    #   stamp_mode       : 固定 start。定位阶段必须让 scan 时间戳比 TF 旧，
    #                      否则 MessageFilter 等不到变换、激光全被丢弃，
    #                      原因见下面 stamp_mode 位置的长注释
    # 注意：localization:=slam_toolbox 时雷达**同样**要用 slam_toolbox 那套
    # （它按 angle_increment 反推点数并校验，参数不配对会刷
    #  "contains 615 range readings, expected 613" 并逐帧抖动），
    # 所以这里的条件是「建图后端是 slam_toolbox 或者 定位后端是 slam_toolbox」。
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
                "'true' if ('", backend, "' == 'slam_toolbox' or '",
                localization, "' == 'slam_toolbox') else 'false'",
            ])),
            # 【定位用 start，不要 center】2026-10-29 实测：
            # center 把 scan.stamp 设成整帧中点，比整帧起始晚 62ms；
            # 而 EKF 的 odom->base_footprint 本身滞后 60~170ms，
            # 于是 scan.stamp 经常落在 TF 最新时刻【之后】→ lookupTransform
            # 抛 ExtrapolationException（实测 5 次里有 1 次）。
            # local_costmap / slam_toolbox 的 tf2 MessageFilter 等不到就丢帧，
            # 队列（10 帧 = 1.25s）满了以后每帧都丢，
            # 表现为日志狂刷
            #   "/scan observation buffer has not been updated for N seconds"
            # 且控制器拿不到激光 → FollowPath 一帧 cmd_vel 都不出 → Abort。
            # start 让 stamp 比现在早 125ms，TF 永远追得上，代价只是转动时
            # 位姿落后半帧（定位阶段车走得慢，可忽略）。
            ('stamp_mode', 'start'),
        ],
        condition=IfCondition(LaunchConfiguration('use_lidar')),
    )

    # 雷达电机启动瞬间也会拉一波电流，排在底盘之后
    lidar_delayed = TimerAction(
        period=delay('lidar_delay'),
        actions=[ydlidar],
    )

    # 深度相机（Orbbec Astra Pro Plus）。vision_node 订阅彩色流，
    # 不再自己开 /dev/video0（同一路 UVC 不能两边抢），所以要有图就必须起它。
    # 一个 astra_camera 进程同时供两边：
    #   彩色 -> /camera/color/image_raw + /camera/color/camera_info（vision_node 用）
    #   配准深度点云 -> /camera/depth/points（semantic_projection 用）
    #
    # 【2026-10-28 降负载】原来开的是 enable_colored_point_cloud：
    #   驱动要逐点查 rgb 图填颜色（640x480=307200 次/帧），实测单进程
    #   吃 66% CPU，3 核板子被压到 load 30+，底盘 /imu /odom 都发不出来。
    #   语义投影只用 xyz + camera_info，颜色用不上，所以改成纯 xyz 点云
    #   （enable_point_cloud），由 depth_image_proc 生成，开销小得多。
    #   注意：depth_registration:=true 时 getDepthCameraInfo() 返回的是
    #   彩色内参 r_intr_p，且深度图 frame_id 是彩色光学系，所以
    #   /camera/depth/points 依然是「配准到彩色」的，投回彩色图不会偏。
    # 必须开 depth_registration：语义投影要用彩色相机内参把点云投回图像。
    use_camera = LaunchConfiguration('use_camera')
    # 点云开关。跟随避障使用语义投影时需要配准点云；纯导航且关闭语义投影时
    # 可手动关闭以节省 USB 带宽和 CPU。
    use_point_cloud = LaunchConfiguration('use_point_cloud')
    use_semantic_projection = LaunchConfiguration('use_semantic_projection')
    use_byte_tracker = LaunchConfiguration('use_byte_tracker')
    camera = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(astra_dir, 'launch', 'astro_pro_plus.launch.xml')
        ),
        launch_arguments=[
            ('depth_registration', 'true'),
            ('enable_point_cloud', use_point_cloud),
            ('enable_colored_point_cloud', 'false'),
            ('enable_ir', 'false'),
            ('color_fps', LaunchConfiguration('color_fps')),
            ('depth_fps', LaunchConfiguration('depth_fps')),
            # 【2026-12-11】开 MJPEG 直通支路。
            # 驱动额外发一份【原始 JPEG】到 color/image_raw/compressed_jpeg，
            # 不做 uvc_mjpeg2rgb 解码、不做色彩转换、不展开成 640x480x3。
            # 网页视频（mjpeg_relay）与视觉推理（vision_node）优先订这条。
            # 原来两路消费者各拿 900KB/帧的 rgb8：
            #   合计 48MB/s DDS + 解码 1 次 + 全图色彩转换 3 次 + 重编码 1 次；
            # 直通后约 20KB/帧，合计 1MB/s，上述四种开销全部消失。
            # 关闭时（vision_jpeg_input:=false）回到原来的 rgb8 链路，功能不受影响。
            ('publish_compressed', LaunchConfiguration('vision_jpeg_input')),
            # Launch configurations are shared across includes; the chassis
            # sets publish_tf=false because EKF owns odom->base_footprint.
            ('publish_tf', 'true'),
            # 【降负载】相机的 6 条外参（camera_link -> *_frame -> *_optical_frame）
            # 是常量，但驱动默认把它们挂在 TransformBroadcaster 上以 10Hz 重发
            # （ob_camera_node.cpp:publishDynamicTransforms 只改时间戳，数值不变）。
            # 于是 /tf 每秒多出 41.5 条假动态变换（占全车 TF 流量的 62%），
            # 每个 tf2 订阅者（nav2 各 server、probe、follow_person、
            # semantic_projection）都要反序列化一遍。实测单个订阅者光订 /tf
            # 就吃 29% CPU，而全车有 8 个这样的订阅者。
            # tf_publish_rate<=0 时驱动改走 StaticTransformBroadcaster，
            # 用 TRANSIENT_LOCAL 只发一次，后加入的节点照样拿得到。
            ('tf_publish_rate', '0.0'),
        ],
        # 【P3】astra_camera 未安装时即使 use_camera:=true 也不硬 include，
        # 避免缺包直接抛异常；由 camera_available 与 use_camera 双重门控。
        condition=IfCondition(PythonExpression([
            "'", use_camera, "'.lower() in ('true','1','yes')",
            " and '", 'true' if camera_available else 'false', "' == 'true'",
        ])),
    )

    # 排在雷达之后、EKF 之前：USB 设备枚举比电机上电轻，但要留出 4s 左右
    # 让 UVC 开流并发出第一帧 camera_info，vision（20s）上去时才有图可订。
    camera_delayed = TimerAction(
        period=delay('camera_delay'),
        actions=[camera],
    )

    # 本文件不建图：SLAM 已移到 cerberus_mapping/mapping.launch.py 单独启动。
    # 定位由 localization:= 决定，map->odom 来源只有两种：
    #   * amcl         —— navigation.launch.py 起 map_server + amcl，由 amcl 发布
    #   * slam_toolbox —— 本文件直接起 localization_slam_toolbox_node，由它发布
    # 两者绝不能同时起（会互相抢 map->odom，表现为位姿持续抖动 / 地图翻倍），
    # 所以 slam_toolbox 分支里会把 map 置空，让 navigation.launch.py 不起 amcl。
    map_yaml = LaunchConfiguration('map')
    use_navigation = LaunchConfiguration('use_navigation')

    # 启动前校验。踩过的坑：
    #  * map:= 写错（~ 没展开、把示例里的 ... 抄进去）时，map_server 在 configure
    #    阶段就失败，lifecycle_manager_localization 把 amcl 一起留在 unconfigured，
    #    没人发 map->odom，Nav2 只刷 "Invalid frame ID map ... does not exist"，
    #    根本看不出是路径错了。
    #  * slam_map:= 指的文件不存在时，slam_toolbox 会安静地以建图模式空跑：
    #    /map 变成一张越建越大的新图，看着像"定位漂移"，其实是压根没加载地图。
    # 所以两种后端都不许静默失败。
    def resolve_localization(context):
        mode = LaunchConfiguration('localization').perform(context).strip().lower()
        acts = []

        # 跟随目标要交给 Nav2 规划时必须同时有定位、传感器和语义代价地图。
        # 任务层用局部跟随（follow_person.use_nav2=false）时不需要 Nav2，
        # 可用 follow_force_nav2:=false 跳过这部分，省下大量 CPU。
        follow_mode = (
            LaunchConfiguration('use_task').perform(context).strip().lower()
            in ('true', '1', 'yes')
            and LaunchConfiguration('task_mode').perform(
                context).strip().lower() == 'follow')
        if follow_mode:
            force_nav2 = LaunchConfiguration('follow_force_nav2').perform(
                context).strip().lower() in ('true', '1', 'yes')
            required = (
                ('use_camera', 'true'),
                ('use_vision', 'true'),
            )
            if force_nav2:
                # 【2026-11-05】不再强制 use_point_cloud。
                # semantic_projection 已改成直接读深度图（depth_source:=image），
                # 不再需要 /camera/depth/points。而那个点云是 640x480=307200 点、
                # 单帧 4.92MB @2.5Hz = 12.3MB/s DDS，把 astra_camera 挤到 57% CPU、
                # 彩色流掉到 11Hz / 深度流掉到 4Hz，视觉检测实际只剩 2.8Hz。
                # 现在点云可以关掉，Nav2 的绕障能力一点不少。
                required = (('use_navigation', 'true'),) + required + (
                    ('use_semantic_projection', 'true'),
                )
            for name, value in required:
                if LaunchConfiguration(name).perform(context).strip().lower() \
                        not in ('true', '1', 'yes'):
                    acts.append(LogInfo(msg=(
                        f'bringup: follow 依赖 {name}，已强制启用')))
                    acts.append(SetLaunchConfiguration(name, value))
            if force_nav2:
                acts.append(LogInfo(msg=(
                    'bringup: follow 使用相机/深度生成 map 系目标，'
                    '由 Nav2 结合 /scan 与 /semantic_obstacles 规划避障。')))
            else:
                # 局部跟随不需要 Nav2，也不要点云/语义投影。这里主动关掉，
                # 让 follow_force_nav2:=false 一条参数就够，不必再记住
                # 额外传 use_navigation:=false。
                #
                # 实测依据（Orange Pi AI Pro，3 核，load 20+）：
                #   Nav2 全套（bt_navigator 13% + controller 11.5% +
                #   lifecycle_manager 11.2% + behavior 10.3% + planner 10% +
                #   smoother 8.4% + waypoint 7.7% + velocity_smoother 7.2%）
                #   ≈ 79% CPU；
                #   semantic_projection 32% CPU；
                #   /camera/depth/points 单帧 4.92MB @2.5Hz = 12.3MB/s DDS。
                # 这三项一并关掉后，astra_camera 不再被点云拖住，
                # 彩色流从 11Hz 回升、深度流从 4Hz 回升，跟随才真的顺。
                for name in ('use_navigation', 'use_point_cloud',
                             'use_semantic_projection'):
                    acts.append(SetLaunchConfiguration(name, 'false'))
                acts.append(LogInfo(msg=(
                    'bringup: follow_force_nav2:=false，已关闭 Nav2 / 点云 / '
                    '语义投影；跟随由 follow_person 局部控速（task_params.yaml '
                    '里 use_nav2 需为 false），避障靠 /scan + 深度图非地面检测')))

        if mode not in ('amcl', 'slam_toolbox', 'none'):
            acts.append(LogInfo(msg='[bringup][ERROR] localization:=' + mode
                                + ' 无效，只支持 amcl / slam_toolbox / none，'
                                '本次按 amcl 处理'))
            acts.append(SetLaunchConfiguration('localization', 'amcl'))
            mode = 'amcl'

        # ---- none 分支：不要全局地图 ----
        # 全局代价地图改成滚动窗口 + odom 坐标系，只依赖 odom->base_footprint，
        # 不开 map_server / amcl / slam_toolbox。
        # 用于“视觉跟随只需要局部避障”的场景。
        if mode == 'none':
            acts.append(SetLaunchConfiguration('map', ''))
            acts.append(LogInfo(msg=(
                'bringup: localization:=none，全局代价地图滚动（odom 系），'
                '不启动地图与定位')))
            # 必须立刻返回：SetLaunchConfiguration 要等动作列表执行后才生效，
            # 若继续往下走，后面 amcl 分支用 LaunchConfiguration('map') 读到的
            # 仍是原始值（room_1025.yaml），会把 map 又传下去并打印
            # “定位后端 = amcl”，与上面的 none 日志自相矛盾。
            return acts

        if mode == 'slam_toolbox':
            raw = LaunchConfiguration('slam_map').perform(context).strip()
            prefix = os.path.expanduser(raw) if raw else ''
            pg = prefix + '.posegraph'
            data = prefix + '.data'
            if prefix and os.path.isfile(pg) and os.path.isfile(data):
                acts.append(LogInfo(msg='bringup: 定位后端 = slam_toolbox，'
                                        'posegraph -> ' + prefix))
                acts.append(SetLaunchConfiguration('slam_map', prefix))
                # slam_toolbox 自己发 map->odom，不能再让 navigation 起 map_server+amcl
                acts.append(SetLaunchConfiguration('map', ''))
                # ---- 全局栅格图 ----
                # localization_slam_toolbox_node 的 /map 只渲染【当前位置附近】：
                # 它靠 scan_buffer 里的近期扫描重建栅格，不是整个 posegraph。
                # 而 global_costmap.static_layer 订阅的就是 /map，于是全局代价
                # 地图只有一小块；远处目标点落在图外 = NO_INFORMATION，
                # 配合 track_unknown_space:true + allow_unknown:false，
                # 表现就是“有些点发下去车不动”。
                # 所以另起 map_server 发完整静态图给 /map，
                # slam_toolbox 自己的局部图 remap 到 /slam_toolbox/map（只用于看）。
                gm = LaunchConfiguration('global_map').perform(context).strip()
                gm = os.path.expanduser(gm) if gm else (prefix + '.yaml')
                if os.path.isfile(gm):
                    acts.append(SetLaunchConfiguration('global_map', gm))
                    acts.append(SetLaunchConfiguration('use_global_map', 'true'))
                    acts.append(LogInfo(msg='bringup: 全局静态地图 -> ' + gm))
                else:
                    acts.append(SetLaunchConfiguration('use_global_map', 'false'))
                    acts.append(LogInfo(msg='\n'.join([
                        '[bringup][WARN] 没找到与 posegraph 配套的栅格图，'
                        '本次只有局部地图。',
                        '  期望路径 : ' + gm,
                        '  后果：global_costmap 只覆盖车周围一小块，',
                        '        远处目标点会因落在图外而规划失败（车不动）。',
                        '  生成办法：建图时用 map_saver 存一份同名前缀的 yaml：',
                        '    ros2 run nav2_map_server map_saver_cli -f ' + prefix,
                    ])))
                return acts
            acts.append(LogInfo(msg='\n'.join([
                '[bringup][WARN] 找不到可用的 posegraph，本次回退到 amcl 定位。',
                '  slam_map:= 传入     : ' + (raw or '(空)'),
                '  需要同时存在这两个  : ' + (pg or '<前缀>.posegraph'),
                '                        ' + (data or '<前缀>.data'),
                '  可用的 posegraph    : '
                + (', '.join(available_posegraphs()) or '(无)'),
                '  原因：slam_toolbox 只认自己序列化的 .posegraph；',
                '        cartographer 的 .pbstream、map_saver 的 .pgm+.yaml 都读不了。',
                '  生成办法（一次性：用 slam_toolbox 重建一遍地图再保存）：',
                '    ros2 launch cerberus_mapping mapping.launch.py backend:=slam_toolbox',
                '    # 走完一圈后，把图序列化成 posegraph（路径不带扩展名）：',
                '    ros2 service call /slam_toolbox/serialize_map '
                'slam_toolbox/srv/SerializePoseGraph '
                "\"{filename: '/abs/path/maps/room_1028'}\"",
            ])))
            acts.append(SetLaunchConfiguration('localization', 'amcl'))
            mode = 'amcl'
            # 回退到 amcl 时必须补一个地图路径：调用方常常只传了 slam_map，
            # 没传 map，此时 map 仍是 bringup 的默认值（默认不为空）；
            # 但如果默认值也被父 launch 覆盖成空（父 launch 声明了同名参数时
            # 会这样），导航会静默不启动，只剩一句「既没有地图也没有 posegraph」。
            # 这里兜到 default_map，让「有 yaml 就一定能导航」。
            if not LaunchConfiguration('map').perform(context).strip():
                if os.path.isfile(default_map):
                    acts.append(SetLaunchConfiguration('map', default_map))
                    acts.append(LogInfo(
                        msg='bringup: 回退 amcl 时 map 为空，已兜底用 ' + default_map))

        # ---- amcl 分支：校验 map yaml ----
        raw = LaunchConfiguration('map').perform(context).strip()
        if not raw:
            return acts
        path = os.path.expanduser(raw)
        # 允许 map:=~/xxx —— map_server 自己不展开 ~，统一换成绝对路径
        if path != raw:
            acts.append(SetLaunchConfiguration('map', path))
        if os.path.isfile(path):
            acts.append(LogInfo(msg='bringup: 定位后端 = amcl，地图文件 -> ' + path))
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

    # 导航要起，必须「use_navigation 为真」+「有定位源」：
    # amcl 靠 map 非空，slam_toolbox 靠 localization 的取值。
    nav_ok = PythonExpression([
        "'true' if ('", use_navigation, "'.lower() in ('true','1','yes'))"
        " and ('", map_yaml, "' != '' or '", localization, "' in "
        "('slam_toolbox','none')) else 'false'",
    ])
    map_missing = PythonExpression([
        "'true' if ('", use_navigation, "'.lower() in ('true','1','yes'))"
        " and ('", map_yaml, "' == '' and '", localization, "' not in "
        "('slam_toolbox','none')) else 'false'",
    ])

    # initial_pose:="x,y,yaw" —— 可选的手动覆盖。
    # amcl 的默认值写在 nav2_params.yaml（set_initial_pose: true + 0,0,0）；
    # slam_toolbox 不给就沿用 posegraph 里记录的最后一个位姿。
    # yaw 用**度**，逆时针为正。给了就在定位节点起来后自动发一次 /initialpose
    # —— amcl 和 localization_slam_toolbox_node 都订阅这个话题。
    initial_pose = LaunchConfiguration('initial_pose')
    pose_ok = PythonExpression([
        "'true' if ('", initial_pose, "' != '')"
        " and ('", use_navigation, "'.lower() in ('true','1','yes'))"
        " and ('", map_yaml, "' != '' or '", localization, "' == 'slam_toolbox')"
        " else 'false'",
    ])

    # slam_toolbox 定位节点。
    # 用它而不是 async_slam_toolbox_node + mode:=localization：这个可执行文件
    # 在构造时就锁定 LOCALIZATION 模式，不会因为参数漏传而悄悄退化成建图
    # （退化的症状是 /map 越建越大，看着像"定位漂移"）。
    #
    # 参数 = slam_params.yaml（与建图共用）+ 下面这份 dict 覆盖。
    # do_loop_closing 关掉：地图已经固定，闭环搜索纯浪费 CPU。
    slam_localization = Node(
        package='slam_toolbox',
        executable='localization_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        # 【自愈】slam_toolbox 是 map->odom 的唯一发布者，进程一死定位就没了：
        # Nav2 的 controller/planner 会全线刷 "Transform data too old" 且
        # 永久不自恢复（只能人工重启整栈）。respawn 后它会重新序列化 posegraph
        # 并回到上次位姿，几秒内恢复。delay 给 3s：它加载 posegraph
        # 需要时间，太快会反复冲突。
        respawn=True,
        respawn_delay=3.0,
        parameters=[
            os.path.join(mapping_dir, 'config', 'slam_params.yaml'),
            {
                'use_sim_time': False,
                'mode': 'localization',
                # 节点名仍是 slam_toolbox，service/TF 前缀和建图模式一致，
                # 所以 /slam_toolbox/serialize_map 之类的手感不变
                'map_file_name': slam_map,
                'do_loop_closing': False,
                # 定位模式必须给初始位姿，否则 slam_toolbox 直接 ERROR 后退出
                # （"Map starting pose not specified"）。posegraph 里记录的位姿
                # 在这版 slam_toolbox 里不会被当作定位起点，不能依赖它。
                # 这里给 0,0,0 让节点先活下来；真实位姿用 initial_pose:="x,y,yaw"
                # 或 RViz 的 2D Pose Estimate 发 /initialpose 覆盖。
                'map_start_pose': [0.0, 0.0, 0.0],
            },
        ],
        # 有全局静态图时把 slam 自己的局部 /map 挪走，免得和 map_server 抢话题
        # （两者都发 /map 的话，global_costmap 会间隙性收到小块地图，
        #   表现为代价地图一会儿大一会儿小、规划时好时坏）。
        remappings=[
            ('map', PythonExpression([
                "'/slam_toolbox/map' if '", use_global_map,
                "' == 'true' else 'map'",
            ])),
        ],
        # 只有真要开导航（或显式要求）时才起定位节点。
        # 以前这里只看 localization 取值，于是 use_navigation:=false 时
        # slam_toolbox 定位节点依然会起来：它找不到 map_start_pose，
        # 日志刷 "Map starting pose not specified"，定位慢慢收敛到错误位置，
        # 全局代价地图于是和地图对不上 —— 而这些在只用底盘/跟随时毫无意义。
        condition=IfCondition(PythonExpression([
            "'true' if ('", localization, "' == 'slam_toolbox')",
            " and ('", use_navigation, "'.lower() in ('true','1','yes'))",
            " else 'false'",
        ])),
    )

    # 全局静态栅格图。只发地图，不发 TF（map->odom 仍由 slam_toolbox 提供）。
    # 不复用 nav2_bringup 的 localization_launch.py，因为那份会把 amcl 一起起，
    # amcl 也发 map->odom，两个节点抢同一个变换 → 位姿持续抖动。
    global_map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        # 【自愈】map_server 死了 global_costmap 就拿不到静态地图。
        # 代价很小（只读一次 yaml），直接开 respawn。
        respawn=True,
        respawn_delay=2.0,
        parameters=[{
            'yaml_filename': global_map,
            'use_sim_time': False,
            'topic_name': 'map',
        }],
        condition=IfCondition(use_global_map),
    )

    global_map_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_global_map',
        output='screen',
        # lifecycle_manager 本身死了就没有人管 map_server 的激活状态，
        # 而且它常驻吃 ~10% CPU（bond 唤醒），必须自动拉起。
        respawn=True,
        respawn_delay=2.0,
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['map_server'],
        }],
        condition=IfCondition(use_global_map),
    )

    slam_delayed = TimerAction(
        period=delay('slam_delay'),
        actions=[
            global_map_server,
            # 错开 3s：lifecycle_manager 在 autostart 时若 map_server 还没
            # 出现，bond 会失败并退出
            TimerAction(period=3.0, actions=[global_map_lifecycle]),
            slam_localization,
        ],
    )

    # Nav2 用定位节点发的 map->odom、底盘的 odom->base_footprint、
    # 雷达 /scan 和 chassis_driver 的 /cmd_vel 接口。
    static_nav2_params = os.path.join(
        navigation_dir, 'config', 'nav2_params.yaml')
    rolling_nav2_params = os.path.join(
        navigation_dir, 'config', 'nav2_params_rolling.yaml')
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(navigation_dir, 'launch', 'navigation.launch.py')
        ),
        condition=IfCondition(nav_ok),
        launch_arguments=[
            ('use_sim_time', 'false'),
            ('autostart', 'true'),
            # 只有 amcl 分支才把 map 传下去 —— 非空时 navigation 会额外起
            # map_server + amcl。slam_toolbox / none 分支必须给空串，
            # 否则两个节点抢 map->odom，位姿会持续抖动。
            ('map', PythonExpression([
                "'' if '", localization, "' in ('slam_toolbox','none') else '",
                map_yaml, "'",
            ])),
            # none 分支用滚动全局代价地图（odom 系），不需要静态地图
            ('nav2_params', PythonExpression([
                "'", rolling_nav2_params, "' if '", localization,
                "' == 'none' else '", static_nav2_params, "'",
            ])),
            # 本层 26s 只负责把「定位链 + 导航链」整体拉起来，两条链内部
            # 还要再错峰 8s：先让 map_server + amcl 把 map->odom 建起来，
            # 再起 Nav2。两条链同时展开时 planner_server 的 global_costmap
            # 会永久阻塞在 activate 等 map 坐标系（实测刷 127 条
            # "Timed out waiting for transform ... frame does not exist"
            # 整整 63 秒），因为 Costmap2DROS::activate() 那个等待是无限
            # 循环，Humble 没暴露超时参数。详见 navigation.launch.py。
            ('navigation_delay', '8.0'),
            # 多点导航（nav2 waypoint_follower）默认不起：本车行为树不用它，
            # 面板也没有 nav.waypoints 入口，实测常驻 10.5% CPU。
            ('use_waypoint_follower', LaunchConfiguration(
                'use_waypoint_follower')),
        ],
    )

    navigation_delayed = TimerAction(
        period=delay('navigation_delay'),
        actions=[navigation],
    )

    set_pose = Node(
        package='cerberus_bringup_cpp',
        # C++ 版（src/set_initial_pose.cpp）。原 Python 脚本已归档到
        # _archive/python_impl/cerberus_bringup_cpp/，不再是 ROS 可执行入口。
        executable='set_initial_pose',
        name='set_initial_pose',
        output='screen',
        parameters=[{'pose': initial_pose}],
        condition=IfCondition(pose_ok),
    )

    # 必须晚于 Nav2 起来且定位节点完成激活，否则发出去的位姿没订阅读者
    set_pose_delayed = TimerAction(period=delay('set_pose_delay'), actions=[set_pose])

    # ---- 多功能任务层 ----
    # 必须晚于视觉（follow_person 要有 /cerberus/detections 和 camera_info）
    # 和 Nav2（follow/waypoint 都依赖它）。初始模式由 task_mode 决定；
    # follow 模式在所有依赖启动后进入任务层。
    #
    # cerberus_task_cpp 没编译时不能把整机一起搞挂：这里降级成一条提示，
    # 其余部分照常启动（use_task 不生效，底盘继续直接订 cmd_vel）。
    try:
        task_dir = get_package_share_directory('cerberus_task_cpp')
    except Exception:                      # noqa: BLE001 - 包没装
        task_dir = ''

    task_warn = LogInfo(
        msg='[bringup][ERROR] 找不到 cerberus_task_cpp 包，use_task 不生效；'
            '请先 colcon build --packages-select cerberus_task_cpp',
        condition=IfCondition(PythonExpression([
            "'true' if '", use_task, "'.lower() in ('true','1','yes') and '",
            '1' if task_dir else '0', "' != '1' else 'false'",
        ])),
    )

    if task_dir:
        task = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(task_dir, 'launch', 'task.launch.py')),
            condition=IfCondition(PythonExpression([
                "'true' if '", use_task,
                "'.lower() in ('true','1','yes') else 'false'",
            ])),
            # 显式传 params_file 名字：本文件已给底盘/雷达/视觉用过
            # params_file，launch 配置是全局的，不传会继承上一个包的那份
            launch_arguments=[
                ('mode', task_mode),
                ('task_params',
                 os.path.join(task_dir, 'config', 'task_params.yaml')),
                # 全局/局部跟随开关：false 时 task.launch 会把 follow_person
                # 的 use_nav2 覆盖成 false，与本文件强制/关闭 Nav2 的行为对齐。
                ('follow_force_nav2', LaunchConfiguration('follow_force_nav2')),
            ],
        )
    else:
        # 包没装：这属于误用，task_warn 已经在 use_task:=true 时报过，
        # 这里用一个恒假条件把占位动作关掉，免得每次启动都多一条噪音
        task = LogInfo(
            msg='bringup: cerberus_task_cpp 未安装，任务层已跳过',
            condition=IfCondition(PythonExpression(["'false'"])),
        )

    task_delayed = TimerAction(
        period=delay('task_delay'),
        actions=[task],
    )

    # 想导航却既没给地图、也没选 slam_toolbox 时，别静静地什么都不发生
    nav_warn = LogInfo(
        msg='bringup: 既没有地图也没有 posegraph，Nav2 不会启动，'
            '没有人发布 map->odom。'
            '要导航请用 localization:=amcl map:=<xxx.yaml>，'
            '或 localization:=slam_toolbox slam_map:=<前缀>；'
            '只跑驱动请加 use_navigation:=false；'
            '要建图请用 ros2 launch cerberus_mapping mapping.launch.py',
        condition=IfCondition(map_missing),
    )

    # 视觉默认启动（相机 + 检测 + 语义障碍）。跑纯导航时用
    # use_vision:=false use_camera:=false 关掉，能省约 30% CPU。
    # 直接 include cerberus_vision_cpp 自己的 launch，相机/模型等参数由该包自理。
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
            # 【2026-12-11】直通开启时改订原始 JPEG 话题。
            # vision_node 的预处理对 encoding=="jpeg" 走直解分支
            # （nv12_preprocessor.cpp），跳过 rgb8→bgr8 的全图转换；
            # 原来 900KB/帧的 rgb8 在 DDS 上也要拷一遍，现在只 20KB。
            # 关直通时退回 rgb8 链路，行为与原来完全一致。
            ('input_topic', PythonExpression([
                "'/camera/color/image_raw/compressed_jpeg'"
                " if '", LaunchConfiguration('vision_jpeg_input'),
                "'.lower() in ('true','1','yes') else "
                "'/camera/color/image_raw'",
            ])),
            # 降级方案：深度相机起不来时（X5 上 OpenNI2 枚举不到深度设备），
            # 让 vision_node 自己直接读 /dev/video0 的 MJPEG 彩色流。
            # 此时必须同时 use_camera:=false，否则两边抢同一路 UVC。
            ('start_camera', LaunchConfiguration('vision_direct_camera')),
            ('video_device', LaunchConfiguration('vision_video_device')),
        ],
        condition=IfCondition(use_vision),
    )

    # 语义障碍投影：检测框 + 深度点云 -> /semantic_obstacles。
    # 与视觉同生共死：没有检测框就没有可投影的东西。
    # 单帧开销很小（限 10Hz，numpy 向量化），但只在需要时才启。
    projection = Node(
        package='cerberus_vision_cpp',
        executable='semantic_projection_node',
        name='semantic_projection',
        # 【自愈】无状态纯转换（检测框+深度 -> 点云），重启代价低。
        # 死了只会少一路语义障碍，但 follow/person 会失去目标饼图。
        respawn=True,
        respawn_delay=3.0,
        parameters=[
            os.path.join(vision_dir, 'config',
                         'semantic_projection_params.yaml'),
        ],
        output='screen',
        # 没点云就没东西可投影；follow 模式会保证两者启用。
        condition=IfCondition(PythonExpression([
            "'true' if ('", use_vision, "'.lower() in ('true','1','yes'))",
            " and ('", use_semantic_projection,
            "'.lower() in ('true','1','yes')) else 'false'",
        ])),
    )

    # ByteTrack 跟踪：/cerberus/detections -> /cerberus/tracks（带 track_id）。
    # 下游两个用途：语义投影估速度后把圆盘换成椭圆；follow_person 锁目标。
    # 依赖 pip 包 supervision（`pip3 install --no-cache-dir --no-deps
    # supervision==0.22.0` + `defusedxml`，原因见 cerberus_vision_cpp/README），
    # 没装时该节点会自己打印安装命令后退出，不影响其他节点。
    tracker = Node(
        package='cerberus_vision_cpp',
        executable='byte_tracker_node',
        name='byte_tracker',
        # 【自愈】alive 时重启代价低（只重建跟踪器）。
        # delay 给 5s：若 supervision 包缺失，节点会报错退出，
        # 5s 间隔可以把日志刷屏速度压到可接受范围。
        respawn=True,
        respawn_delay=5.0,
        parameters=[
            os.path.join(vision_dir, 'config', 'tracker_params.yaml'),
        ],
        output='screen',
        condition=IfCondition(PythonExpression([
            "'true' if ('", use_vision, "'.lower() in ('true','1','yes'))",
            " and ('", use_byte_tracker,
            "'.lower() in ('true','1','yes')) else 'false'",
        ])),
    )

    vision_delayed = TimerAction(
        period=delay('vision_delay'),
        actions=[vision, projection, tracker],
    )

    # 视觉是常驻进程，运行中不用重启就能开关/调参（见 cerberus_vision_cpp/README）
    vision_ctl_hint = LogInfo(
        msg='bringup: 视觉运行中可热切 —— '
            'ros2 service call /cerberus/vision/set_vision '
            'cerberus_msgs/srv/SetVision "{enabled: false}"  '
            '或 ros2 param set /cerberus_vision_cpp vision_enabled false',
        condition=IfCondition(use_vision),
    )

    # 视觉被显式关掉时提醒一下，别让人以为“检测坏了”
    vision_warn = LogInfo(
        msg='bringup: use_vision:=false，视觉未启动（/cerberus/detections 无输出）。'
            '语义障碍（椅子底座、人腿空档）将不会进局部代价地图，'
            '只剩 22.2cm 高的激光平面在避障。要检测请去掉这个参数。',
        condition=IfCondition(PythonExpression([
            "'true' if '", use_vision, "'.lower() not in ('true','1','yes') else 'false'",
        ])),
    )

    # 开了视觉却没开相机 —— 视觉只会安静地等图，不报错，最难查
    # 例外：vision_direct_camera:=true 时视觉自己读 /dev/video0，不需要本文件起相机
    vision_direct_camera = LaunchConfiguration('vision_direct_camera')
    camera_missing_warn = LogInfo(
        msg='bringup: use_vision:=true 但 use_camera:=false。'
            'vision_node 订阅的是深度相机的彩色流 /camera/color/image_raw，'
            '相机不在本文件启动就不会有 /cerberus/detections。'
            '请加 use_camera:=true；若走降级方案则同时加 vision_direct_camera:=true；'
            '若相机已在别的终端起动，可忽略本提示。',
        condition=IfCondition(PythonExpression([
            "'true' if ('", use_vision, "'.lower() in ('true','1','yes') and '",
            use_camera, "'.lower() not in ('true','1','yes') and '",
            vision_direct_camera, "'.lower() not in ('true','1','yes')) else 'false'",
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
            'use_lidar', default_value='true',
            description='是否启动 YDLIDAR 激光雷达。关闭后不能使用依赖雷达的导航/避障'),
        DeclareLaunchArgument(
            'use_vision', default_value='true' if vision_available else 'false',
            description='是否随整机启动视觉节点 (cerberus_vision_cpp) + 语义障碍投影。'
                        '默认 true；纯导航、要省 ~30% CPU 时设 false。'
                        'cerberus_vision_cpp 未安装时强制为 false'),
        DeclareLaunchArgument(
            'use_camera', default_value='true',
            description='是否随整机启动深度相机 (astra_camera)。'
                        'vision_node 订阅它的彩色流，所以默认与视觉一起开；'
                        '纯导航时设 false'),
        DeclareLaunchArgument(
            'vision_direct_camera', default_value='false',
            description='降级开关：让 vision_node 自己直读 video_device 的彩色流，'
                        '不经 astra_camera。深度相机不可用（相机不启动或 '
                        'use_camera:=false）时用这个，否则没有任何图像输入。'
                        '注意它不能与 use_camera:=true 同时开：同一路 UVC '
                        '不能被两边同时占用'),
        DeclareLaunchArgument(
            'vision_video_device', default_value='/dev/video0',
            description='vision_direct_camera 为 true 时 vision_node 打开的设备节点'),
        DeclareLaunchArgument(
            'use_point_cloud', default_value='false',
            description='是否让相机发布配准点云 /camera/depth/points。'
                        '【默认 false】307200 点 x 16B x 30Hz ≈ 147MB/s，'
                        '即使驱动压到 2.5Hz 也占 12.3MB/s DDS，'
                        '会把 astra_camera 顶到 57% CPU、彩色流拖到 11Hz。'
                        'semantic_projection 已改成直接读深度图'
                        '（depth_source:=image），不再需要点云；'
                        '只有想用 RViz/Foxglove 看点云时才设 true'),
        DeclareLaunchArgument(
            'use_semantic_projection', default_value='true',
            description='是否启动语义障碍投影（给 Nav2 代价地图补低矮障碍）。'
                        '默认走深度图（depth_source: image），不需要点云；'
                        'follow 模式会保证启用'),
        DeclareLaunchArgument(
            'use_byte_tracker', default_value='true',
            description='是否启动 ByteTrack 跟踪节点（/cerberus/tracks）。'
                        '关掉后语义投影退化为固定圆盘，follow_person 退回'
                        '「位置接近」连续性判据；需要 pip 包 supervision'),
        DeclareLaunchArgument(
            'color_fps', default_value='30',
            description='彩色帧率。【必须是 30】Astra Pro Plus 的 UVC 只支持 '
                        '640x480@30 这一档 MJPEG；20/15/10 都会让驱动 '
                        '报 "set uvc ctrl error Invalid mode" 后段错误退出 '
                        '（exit -11），表现就是 foxglove 没图像、视觉无输入。 '
                        '想降 CPU 请调 vision 的 infer_interval，不要降帧率'),
        DeclareLaunchArgument(
            'depth_fps', default_value='30',
            description='深度帧率。这台设备的深度同样只有 640x480@30 一档， '
                        '写其他值会被驱动静默回退到 30（日志：'
                        '"Default video mode ...@30Hz"），所以直接写 30 免误导'),
        DeclareLaunchArgument(
            'use_navigation', default_value='true',
            description='是否随整机启动 Nav2 导航 (cerberus_navigation)。'
                        '任务 follow 模式默认会强制启用；'
                        '配合 follow_force_nav2:=false 可跳过'),
        DeclareLaunchArgument(
            'use_waypoint_follower', default_value='false',
            description='是否启动 Nav2 的 waypoint_follower（多点导航）。'
                        '默认 false：本车行为树不用它，面板没有 nav.waypoints '
                        '入口，实测常驻 10.5% CPU。需要 remote_bridge 的 '
                        'nav.waypoints 命令时置 true'),
        DeclareLaunchArgument(
            'vision_jpeg_input', default_value='true',
            description='相机发原始 MJPEG 直通，视觉与网页视频改订 '
                        'color/image_raw/compressed_jpeg。开启后：同一帧不再被 '
                        '解码两次、不再做三趟全图色彩转换、DDS 从 48MB/s '
                        '降到约 1MB/s（astra 实测可省 ~35% CPU）。'
                        '若需要 rgb8 原图（rqt/foxglove）可设 false 回退'),
        DeclareLaunchArgument(
            'follow_force_nav2', default_value='true',
            description='follow 模式下是否强制启用 Nav2/点云/语义投影。'
                        '任务层用局部跟随(follow_person.use_nav2=false)时'
                        '设 false，可省大量 CPU，也不会再刷 costmap 扫描超时'),
        DeclareLaunchArgument(
            'use_task', default_value='false',
            description='是否启动多功能任务层 (cerberus_task_cpp)。默认 false：'
                        '此时底盘直接订 cmd_vel，现有行为完全不变。'
                        '设为 true 后底盘改订 cmd_vel_mux，由 mode_manager 仲裁。'
                        '要用必须同时编译 cerberus_task_cpp'),
        DeclareLaunchArgument(
            'task_mode', default_value='idle',
            description='任务层上电模式：idle / follow / waypoint / estop。'
                        '只有 use_task:=true 时生效。演示跟随用 follow'),
        DeclareLaunchArgument(
            'use_ekf', default_value='true',
            description='是否随整机启动 EKF（轮速+IMU 生成 odom TF）'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='是否启动 rviz2（无显示器时保持 false）'),
        DeclareLaunchArgument(
            'localization', default_value='slam_toolbox',
            description='定位后端：slam_toolbox（扫描匹配，默认）或 amcl（粒子滤波）。'
                        'slam_toolbox 需要 slam_map 指向的 .posegraph/.data，'
                        '缺文件时自动回退 amcl 并打 WARN'),
        DeclareLaunchArgument(
            'map', default_value=default_map,
            description='【amcl 用】已保存地图的 yaml 路径。非空则 navigation '
                        '会起 map_server+amcl。默认自动挑最新且 .yaml+.pgm 齐套的那张；'
                        '路径不存在会报错并跳过导航。'
                        'localization:=slam_toolbox 时本参数被忽略'),
        DeclareLaunchArgument(
            'slam_map', default_value=default_slam_map,
            description='【slam_toolbox 用】posegraph 路径前缀，不带扩展名。'
                        '会读取 <前缀>.posegraph 与 <前缀>.data。'
                        '注意 cartographer 的 .pbstream 和 map_saver 的 .yaml 都读不了'),
        DeclareLaunchArgument(
            'global_map', default_value='',
            description='【slam_toolbox 用】全局静态栅格图的 yaml 路径，由额外的 '
                        'map_server 发布到 /map（只发图不发 TF）。留空则自动用 '
                        '<slam_map>.yaml。必须与 posegraph 是同一次建图产生的，'
                        '否则全局图和定位会错位。缺失时只有局部地图，'
                        '远处目标点会规划失败'),
        DeclareLaunchArgument(
            'use_global_map', default_value='false',
            description='内部开关：由 resolve_localization 根据 global_map 是否存在'
                        '自动设置，不需要手动传'),
        DeclareLaunchArgument(
            'backend', default_value='cartographer',
            description='建图后端的名称，仅用于预置雷达配对参数'
                        '（cartographer / slam_toolbox）。本文件只定位不建图，'
                        '但 localization:=slam_toolbox 时雷达也会自动切到 slam_toolbox 那套参数'),
        DeclareLaunchArgument(
            'initial_pose', default_value='',
            description='导航的初始位姿，格式 "x,y,yaw"（米, 米, 度，逆时针为正）。'
                        '留空则不自动定位，需手动发 /initialpose'),

        # ---- 分步上电的延迟（秒），彼此必须递增且留足间隔 ----
        # 默认节奏（2026-11-21 X5 实测重调）：
        #   底盘5 -> 雷达10 -> 相机14 -> EKF15 -> 视觉18
        #   -> 定位20 -> 导航20+8=28 -> RViz28 -> 位姿26 -> 任务32
        # 实测依据（/tmp/stack_full.log，旧值 6/12/16/18/20/22/26/34/38/44）：
        #   每个阶段实际初始化只用 1~2s，旧值下 Nav2 在 37.9s 就已全部 active，
        #   44s 的总时长里有 6s 是空等。新值把每段间隔压到 3~4s，
        #   仍保留「相机早于视觉、定位早于导航」的依赖顺序。
        # 注意 28s 这个「导航链实际拉起时刻」：navigation.launch.py 内部
        # 还会再错峰 8s，好让 map->odom 先存在（否则 planner_server 会卡死
        # 在 activate）。下面的 set_pose_delay 依赖的是 amcl 而不是 Nav2，
        # 而 amcl 在 20s 就起来了，所以 26s 不用跟着后移。
        DeclareLaunchArgument(
            'stagger', default_value='true',
            description='分步上电；false 表示所有延迟压成 0（排查用，会拉大电流）'),
        DeclareLaunchArgument(
            'chassis_delay', default_value='5.0',
            description='底盘启动延迟(s)，电流最大的部件'),
        DeclareLaunchArgument(
            'wheel_dither', default_value='true',
            description='轮速死区抖振。开启后 0~110mm/s 改为满幅/0 交替，'
                        '转角分辨率从 1.04rad/s 提到 0.26rad/s，'
                        '目标是侧方/后方时不会画大弧。会让轮子一顿一顿，'
                        '若觉得顿挫明显可传 false 关掉'),
        DeclareLaunchArgument(
            'lidar_delay', default_value='10.0',
            description='雷达启动延迟(s)，电机启动也拉电流'),
        DeclareLaunchArgument(
            'camera_delay', default_value='14.0',
            description='深度相机启动延迟(s)，需早于 vision_delay 且留约 4s '
                        '给 UVC 开流、发第一帧 camera_info'),
        DeclareLaunchArgument(
            'ekf_delay', default_value='15.0',
            description='EKF 启动延迟(s)，需晚于底盘和雷达'),
        DeclareLaunchArgument(
            'vision_delay', default_value='18.0',
            description='视觉启动延迟(s)，相机+NPU 初始化吃电流'),
        DeclareLaunchArgument(
            'slam_delay', default_value='20.0',
            description='slam_toolbox 定位节点启动延迟(s)，需晚于 EKF(15s) '
                        '并早于 navigation_delay(20s)，否则 Nav2 等不到 map->odom'),
        DeclareLaunchArgument(
            'navigation_delay', default_value='20.0',
            description='Nav2 启动延迟(s)，需晚于 EKF、SLAM 和雷达。'
                        '这只是把定位链+导航链整体拉起来的时刻，'
                        '导航链内部还会再等 8s 才真正创建进程'),
        DeclareLaunchArgument(
            'rviz_delay', default_value='28.0',
            description='RViz 启动延迟(s)，纯显示但 CPU 占用高'),
        DeclareLaunchArgument(
            'set_pose_delay', default_value='26.0',
            description='自动发初始位姿的延迟(s)，仅当给了 initial_pose 时生效；'
                        '必须晚于 navigation_delay 且留出定位节点激活时间（约 8~12s）'),
        DeclareLaunchArgument(
            'task_delay', default_value='32.0',
            description='任务层启动延迟(s)，必须晚于视觉(18s)和 Nav2'
                        '（导航链实际拉起时刻 20+8=28s，激活再约 4s）；'
                        '本层一上来停在 idle，早一点晚一点只影响可切模式的时刻'),

        # 必须排在所有 DeclareLaunchArgument 之后、任何 include 之前：
        # 它可能改写 use_navigation / map / localization，
        # 后端都靠这些条件决定起不起 Nav2 与 amcl
        OpaqueFunction(function=resolve_localization),

        description,
        chassis_delayed,
        ultrasonic_delayed,
        lidar_delayed,

        camera_delayed,
        ekf_delayed,
        vision_delayed,
        vision_ctl_hint,
        vision_warn,
        camera_missing_warn,

        nav_warn,
        slam_delayed,
        navigation_delayed,
        set_pose_delayed,

        task_warn,
        task_delayed,

        rviz_delayed,
    ])
