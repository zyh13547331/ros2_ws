"""整机 + 远程监控，一条命令拉起全部节点。

和 bringup.launch.py 的分工
---------------------------
  * bringup.launch.py  只负责「车」：底盘 / 雷达 / 相机 / EKF / 视觉 / 定位 /
                       Nav2 / 任务层 / RViz。
  * 本文件             在 bringup 之上补上远程链路：
                       1. monitor_node   MQTT 遥测搬运（纯转发）
                       2. remote_bridge  MQTT 命令 -> ROS 服务/动作（业务）
                       两者默认都起，且延后到任务层（44s）之后。

为什么 monitor 要延后
---------------------
MQTT 一上线就会报 telemetry；如果底盘还没使能、EKF 还没收敛、mode_manager
还没起，云端看到的是「设备在线但一堆 unknown」，很容易被误判成故障。
monitor_delay 默认 50s = bringup 的 task_delay(44s) + 6s 余量。

用法
----
  # 默认：跟随演示（任务层 follow + Nav2 + 远程链路）
  ros2 launch cerberus_bringup_cpp system.launch.py

  # 只跑导航，不要任务层
  ros2 launch cerberus_bringup_cpp system.launch.py use_task:=false

  # 车在家、只想远程看看遥测
  ros2 launch cerberus_bringup_cpp system.launch.py with_bridge:=false

  # 换 broker / 设备号
  ros2 launch cerberus_bringup_cpp system.launch.py \
      broker_host:=192.168.1.10 device_id:=cerberus_02

  # 无显示器时调参
  ros2 launch cerberus_bringup_cpp system.launch.py rviz:=true
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(package, launch_file, arguments, condition=None):
    """按包名 + 文件名 include 一个 launch，arguments 是 {名: 值} 字典。"""
    share = get_package_share_directory(package)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', launch_file)),
        launch_arguments=arguments.items(),
        condition=condition,
    )


def _value(context, name):
    """取一个 launch 参数的值，并去掉首尾空白。"""
    return LaunchConfiguration(name).perform(context).strip()


def _truthy(value):
    """把 launch 传进来的字符串按布尔语义解释（与 ROS launch 的习惯一致）。"""
    return str(value).strip().lower() in ('true', '1', 'yes', 'on')


def _map_defaults():
    """按 bringup.launch.py 的同一套规则算默认值。

    为什么必须在这里算：父 launch 里一旦声明了同名参数（哪怕默认是空串），
    该值就会写进全局 launch context，被 include 的子 launch 读到，
    子 launch 自己的 DeclareLaunchArgument 不会把它改回来。
    之前这里把 map/slam_map 声明成 ''，结果 bringup 拿到的 map 是空，
    amcl 分支直接 return，Nav2 不启动，表现为「没有 map 坐标系」。
    """
    mapping_share = get_package_share_directory('cerberus_mapping')
    dirs = [
        os.path.join(mapping_share, 'maps'),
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
        for directory in dirs:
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
    # 注意：这里返回 map 的【完整 yaml 路径】，map_server 的 yaml_filename
    # 不接受不带扩展名的前缀。
    map_base = newest_complete('.yaml', '.pgm')
    slam_base = newest_complete('.posegraph', '.data')
    return (map_base + '.yaml') if map_base else '', slam_base


def _monitor_defaults():
    """从 cerberus_monitor_cpp 的 monitor_params.yaml 读 broker/设备参数默认值。

    为什么不在这里写死：broker 地址会随现场变（本机回环 / Tailscale / 现场
    网关），只应该在一个地方维护。
    也不能把默认值声明成空串：父 launch 声明的同名参数写进全局 context 后，
    include 的子 launch 读到的是这个空串，monitor.launch 再把 '' 转 int 就炸
    （invalid literal for int()）。所以这里必须给出真值。
    """
    fallback = {
        'broker_host': '127.0.0.1',
        'broker_port': '1883',
        'device_id': 'cerberus_01',
        'mqtt_topic_prefix': 'cerberus',
        'mqtt_client_id': '',
    }
    try:
        share = get_package_share_directory('cerberus_monitor_cpp')
        path = os.path.join(share, 'config', 'monitor_params.yaml')
        with open(path, 'r', encoding='utf-8') as handle:
            data = yaml.safe_load(handle) or {}
        params = (data.get('cerberus_monitor') or {}).get('ros__parameters') or {}
    except (KeyError, OSError, yaml.YAMLError):
        return fallback
    return {key: str(params.get(key, value))
            for key, value in fallback.items()}


def _voice_params():
    """语音参数文件路径；包没装时返回空串（由调用方决定是否跳过）。"""
    try:
        return os.path.join(
            get_package_share_directory('cerberus_voice_cpp'),
            'config', 'voice_params.yaml')
    except Exception:
        return ''


def _setup(context):
    """延迟值要在这里求值：TimerAction 的 period 必须是 float。

    空字符串的「路径型」参数不能直接透传：bringup 里 map/slam_map 的默认值
    是包内预置地图，传一个 '' 会把默认值覆盖成空，amcl 分支会直接判定
    「地图不存在」并跳过导航。所以这里求值后只保留非空项。
    """
    monitor_delay = float(_value(context, 'monitor_delay') or 50.0)

    bringup_args = {
        'use_task': LaunchConfiguration('use_task'),
        'task_mode': LaunchConfiguration('task_mode'),
        'use_navigation': LaunchConfiguration('use_navigation'),
        # 多点导航（Nav2 waypoint_follower）默认 false，靠 bringup 透传下去
        'use_waypoint_follower': LaunchConfiguration('use_waypoint_follower'),
        # MJPEG 直通：相机发原始 JPEG，视觉与网页视频改订压缩话题
        'vision_jpeg_input': LaunchConfiguration('vision_jpeg_input'),
        'use_lidar': LaunchConfiguration('use_lidar'),
        'use_vision': LaunchConfiguration('use_vision'),
        'use_camera': LaunchConfiguration('use_camera'),
        'use_semantic_projection': LaunchConfiguration(
            'use_semantic_projection'),
        'use_byte_tracker': LaunchConfiguration('use_byte_tracker'),
        # 跟随走全局(Nav2 绕障)还是局部(P 控)。同一个布尔既决定 bringup 是否
        # 强制起 Nav2，也决定 follow_person 的 use_nav2，二者不会打架。
        'follow_force_nav2': LaunchConfiguration('follow_force_nav2'),
        'localization': LaunchConfiguration('localization'),
        'backend': LaunchConfiguration('backend'),
        'rviz': LaunchConfiguration('rviz'),
        'stagger': LaunchConfiguration('stagger'),
    }
    for key in ('map', 'slam_map', 'global_map', 'initial_pose'):
        if _value(context, key):
            bringup_args[key] = LaunchConfiguration(key)

    monitor_args = {
        'with_bridge': LaunchConfiguration('with_bridge'),
        # 这四个必须总是传（且非空）：父 launch 声明了就进全局 context，
        # 子 launch 会读到它，留空串会把子 launch 的默认值覆盖成 ''。
        'broker_host': LaunchConfiguration('broker_host'),
        'broker_port': LaunchConfiguration('broker_port'),
        'device_id': LaunchConfiguration('device_id'),
        'mqtt_topic_prefix': LaunchConfiguration('mqtt_topic_prefix'),
        'teleop_topic': LaunchConfiguration('teleop_topic'),
        'teleop_mode': LaunchConfiguration('teleop_mode'),
    }
    if _value(context, 'mqtt_client_id'):
        monitor_args['mqtt_client_id'] = LaunchConfiguration('mqtt_client_id')

    bringup = _include('cerberus_bringup_cpp', 'bringup.launch.py', bringup_args)

    # 网页面板的视频源：cerberus_video_cpp 的 mjpeg_relay 把 ROS 图像转 MJPEG。
    # 不用 ffmpeg 直读 /dev/video0——相机被 OpenNI2 独占，V4L2 节点根本不存在。
    # 为什么不用 web_video_server：它忽略 fps 参数，而且帧会排队——客户端带宽
    # 跟不上时队列越积越长，表现为「车都开过去了画面还没到」。mjpeg_relay
    # 每个连接永远只发最新帧，旧帧直接丢，延迟因此有上界。
    web_video = TimerAction(
        period=monitor_delay,
        actions=[Node(
            package='cerberus_video_cpp',
            executable='mjpeg_relay',
            name='mjpeg_relay',
            output='screen',
            parameters=[{
                'host': _value(context, 'web_video_host') or '127.0.0.1',
                'port': int(_value(context, 'web_video_port') or 8090),
                # 【2026-12-11】直通开启时改订原始 JPEG 话题。
                # mjpeg_relay 的工作本来就是“把图转成 JPEG 发出去”；
                # 输入如果是 rgb8，它要 rgb→bgr→resize→imencode；
                # 而相机驱动已经把原始 JPEG 放在 compressed_jpeg 上了，
                # 请求宽高与帧一致时直接转发字节，零解码零编码。
                # 关直通时自动退回 rgb8 链路，行为与原来完全一致。
                'topic': ('/camera/color/image_raw/compressed_jpeg'
                          if _truthy(_value(context, 'vision_jpeg_input'))
                          else '/camera/color/image_raw'),
                # 10 -> 20：遥控手感的关键。mjpeg_relay 每连接只发最新帧、
                # 旧帧直接丢（见上面注释），所以提高 fps 不会堆积延迟，
                # 只是把「按方向键到看见车动」的等待从 100ms 降到 50ms。
                'fps': int(_value(context, 'web_video_fps') or 20),
                # 60 -> 55：实测 640x480@q60 单帧 21.9KB / 1.8Mbps，走
                # Tailscale 中继时会在链路排队；q55 单帧约 17KB，肉眼几乎
                # 看不出差别，但排队延迟明显下降。
                'quality': int(_value(context, 'web_video_quality') or 55),
            }],
            condition=IfCondition(LaunchConfiguration('with_web_video')),
        )],
    )

    # 监控链路只有 cpp 一套实现（monitor_node 22.7%->2.9%、
    # remote_bridge 58%->7.9%）。Python 包已整个撤出 src，历史实现见
    # _archive/python_impl/cerberus_monitor/。
    monitor = TimerAction(
        period=monitor_delay,
        actions=[_include(
            'cerberus_monitor_cpp', 'monitor.launch.py', monitor_args,
            condition=IfCondition(LaunchConfiguration('with_monitor')),
        )],
    )

    # 语音：必须显式传 params_file。voice.launch.py 也声明了同名参数，而
    # launch 的配置是全局的、DeclareLaunchArgument 遇到已存在的名字不会写默认值，
    # 不传就会继承前面底盘/雷达/视觉用过的那份（症状：语音参数全部缺失，
    # 回落到代码里的默认值，表现为「改了 yaml 不生效」）。
    #
    # 延后到任务层之后：语音命中指令要调 mode_manager 的 set_mode 服务，
    # 服务没起来时会记一条 WARN 并丢掉这条指令。等它起来再开麦更稳。
    voice_params = _voice_params()
    if voice_params:
        voice = TimerAction(
            period=float(_value(context, 'voice_delay') or 40.0),
            actions=[_include(
                'cerberus_voice_cpp', 'voice.launch.py',
                {'params_file': voice_params},
                condition=IfCondition(LaunchConfiguration('use_voice')),
            )],
        )
    else:
        # 包没装：use_voice:=true 时的误用告警，而不是静默不做事
        voice = LogInfo(
            msg='system: cerberus_voice_cpp 未安装，语音节点已跳过',
            condition=IfCondition(LaunchConfiguration('use_voice')),
        )

    # 云端商品咨询网关：订阅 voice 节点的 consult 状态，POST 云端，
    # 拿回 text + base64 mp3（TTS），解码后 aplay 播报并发 /cerberus/voice/reply
    # 给网页气泡。**没有它，唤醒后说商品问题只会静默无回应。**
    # 它必须晚于 voice 起来（订阅早于 voice 发布才收得到 consult），
    # 但比 voice 晚一点点就够，不用单独延时——voice 延迟 40s 已经大于这里。
    cloud = TimerAction(
        period=float(_value(context, 'voice_delay') or 40.0) + 2.0,
        actions=[Node(
            # C++ 实现（cerberus_cloud_cpp）。节点名/话题名/参数名与 Python 版
            # 完全一致，语音节点与网页都无感。Python 版已归档到
            # _archive/python_impl/cerberus_cloud/。
            package='cerberus_cloud_cpp',
            executable='cloud_gateway_node',
            name='cloud_gateway',
            output='screen',
            emulate_tty=True,
            parameters=[{'playback_device': LaunchConfiguration('cloud_playback_device')}],
            condition=IfCondition(LaunchConfiguration('use_cloud')),
        )],
    )
    return [bringup, web_video, monitor, voice, cloud]


def generate_launch_description():
    mqtt = _monitor_defaults()
    return LaunchDescription([
        # ---- 车辆侧（透传给 bringup.launch.py）----
        DeclareLaunchArgument(
            'use_task', default_value='true',
            description='是否启动任务层（mode_manager + 跟随节点）。'
                        '默认 true：完整演示要它；纯导航时设 false'),
        DeclareLaunchArgument(
            'task_mode', default_value='follow',
            description='任务层上电模式：idle / follow / waypoint / estop'),
        DeclareLaunchArgument(
            'use_navigation', default_value='true',
            description='是否启动 Nav2。跟随的 use_nav2 模式依赖它'),
        DeclareLaunchArgument(
            'use_waypoint_follower', default_value='false',
            description='是否启动 Nav2 的多点导航节点 waypoint_follower。'
                        '默认 false（本车不用，省 ~10.5% CPU）；'
                        '需要 remote_bridge 的 nav.waypoints 命令时置 true'),
        DeclareLaunchArgument(
            'vision_jpeg_input', default_value='true',
            description='相机发原始 MJPEG 直通，视觉与网页视频改订 '
                        'color/image_raw/compressed_jpeg。AI 推理和网页视频都只 '
                        '需要压缩帧，直通后省掉解码/色彩转换/重编码与 '
                        '48MB/s 的 DDS 带宽。需要 rgb8 原图时设 false 回退'),
        DeclareLaunchArgument(
            'follow_force_nav2', default_value='true',
            description='跟随模式：true=全局(Nav2 规划绕障，需定位+代价地图，'
                        'CPU 重)；false=局部(深度测距+前向激光 P 控，省 '
                        '~110% CPU，只保证正前/转向扇区不撞)。仅 task_mode='
                        'follow 时生效；改后需重启整机栈'),
        DeclareLaunchArgument(
            'use_lidar', default_value='true',
            description='是否启动 YDLIDAR；关闭时不能启用导航'),
        DeclareLaunchArgument(
            'use_vision', default_value='true',
            description='是否启动视觉节点'),
        DeclareLaunchArgument(
            'use_camera', default_value='true',
            description='是否启动深度相机（相机在别的终端起时设 false）'),
        DeclareLaunchArgument(
            'use_semantic_projection', default_value='true',
            description='是否启动语义障碍投影（/semantic_obstacles）'),
        DeclareLaunchArgument(
            'use_byte_tracker', default_value='true',
            description='是否启动 ByteTrack 跟踪（/cerberus/tracks）'),
        DeclareLaunchArgument(
            'localization', default_value='slam_toolbox',
            description='定位后端：slam_toolbox 或 amcl'),
        DeclareLaunchArgument(
            'map', default_value=_map_defaults()[0],
            description='【amcl 用】地图 yaml。默认自动挑包内/源码目录里'
                        '「最新且 .yaml+.pgm 齐套」的那张；'
                        'localization:=slam_toolbox 时本参数被忽略'),
        DeclareLaunchArgument(
            'slam_map', default_value=_map_defaults()[1],
            description='【slam_toolbox 用】posegraph 路径前缀（不带扩展名）。'
                        '默认自动挑「最新且 .posegraph+.data 齐套」的那个'),
        DeclareLaunchArgument(
            'global_map', default_value='',
            description='【slam_toolbox 用】全局栅格图 yaml，留空则用 '
                        '<slam_map>.yaml'),
        DeclareLaunchArgument(
            'initial_pose', default_value='',
            description='初始位姿 "x,y,yaw"，留空则不自动定位'),
        DeclareLaunchArgument(
            'backend', default_value='cartographer',
            description='建图后端名，仅用于雷达参数配对提示'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='是否启动 RViz'),
        DeclareLaunchArgument(
            'stagger', default_value='true',
            description='分步上电（false 仅排错用）'),

        # ---- 远程链路 ----
        DeclareLaunchArgument(
            'with_monitor', default_value='true',
            description='是否启动 MQTT 监控链路（monitor_node + remote_bridge）'),
        DeclareLaunchArgument(
            'with_bridge', default_value='true',
            description='是否启动 remote_bridge（命令下行）。'
                        'false 时只有遥测上行，收不到任何控制命令'),
        DeclareLaunchArgument(
            'broker_host', default_value=mqtt['broker_host'],
            description='MQTT broker 地址；默认取 monitor_params.yaml'),
        DeclareLaunchArgument(
            'broker_port', default_value=mqtt['broker_port'],
            description='MQTT broker 端口；默认取 monitor_params.yaml'),
        DeclareLaunchArgument(
            'device_id', default_value=mqtt['device_id'],
            description='设备号，决定 MQTT 主题 <prefix>/<device_id>/*；'
                        '默认取 monitor_params.yaml'),
        DeclareLaunchArgument(
            'mqtt_client_id', default_value='',
            description='MQTT client_id，留空由 driver 生成'),
        DeclareLaunchArgument(
            'mqtt_topic_prefix', default_value=mqtt['mqtt_topic_prefix'],
            description='MQTT 主题前缀；默认取 monitor_params.yaml'),
        DeclareLaunchArgument(
            'teleop_topic', default_value='cmd_vel_teleop',
            description='远程人工控制发布的话题。必须与 mode_manager 的 '
                        'source_teleop 一致，否则指令会被仲裁器丢掉'),
        DeclareLaunchArgument(
            'teleop_mode', default_value='teleop',
            description='teleop.enable 时切到的模式。空串表示不切模式'
                        '（此时若 mode_manager 在线，人工控制会被它发 0 覆盖）'),
        DeclareLaunchArgument(
            'monitor_delay', default_value='50.0',
            description='监控链路启动延迟(s)，需晚于任务层的 44s'),

        # ---- 语音 ----
        DeclareLaunchArgument(
            'use_voice', default_value='false',
            description='是否启动语音节点（唤醒「乐乐」+ 指令识别）。'
                        '【2026-12-11 改默认 false】它是常驻进程：ALSA 16k '
                        '采集 + Silero VAD 推理线程，实测常驻 12.4% CPU / '
                        '345MB 内存，即使整晚没人说话也在跑。纯导航/建图/'
                        '跟随场景不需要它；要语音控制时显式加 use_voice:=true。'
                        'false 时网页面板的语音卡片会一直显示空闲'),
        DeclareLaunchArgument(
            'voice_delay', default_value='40.0',
            description='语音节点启动延迟(s)。需晚于任务层，否则 voice 调 '
                        'mode_manager 的 set_mode 服务会失败'),

        # ---- 云端商品咨询 ----
        DeclareLaunchArgument(
            'use_cloud', default_value='false',
            description='是否启动云端商品咨询网关。【2026-12-11 改默认 false】'
                        '它订的是 voice 节点的 /cerberus/voice/consult，'
                        'use_voice:=false 时根本没有输入，只是个常驻进程。'
                        '要用商品咨询时同时加 use_voice:=true use_cloud:=true'),
        DeclareLaunchArgument(
            'cloud_playback_device', default_value='plughw:0,0',
            description='云端 TTS 播报用的 ALSA 设备。必须与 voice 的 '
                        'alsa_device 同声卡，否则播报和唤醒应答会互相抢时钟'),

        # ---- 视频（网页面板的 <img>）----
        DeclareLaunchArgument(
            'with_web_video', default_value='true',
            description='是否启动 mjpeg_relay（低延迟 MJPEG 视频流，面板视频卡用）'),
        DeclareLaunchArgument(
            'web_video_port', default_value='8090',
            description='mjpeg_relay 端口'),
        DeclareLaunchArgument(
            'web_video_host', default_value='127.0.0.1',
            description='mjpeg_relay 监听地址；仅可信网络需直连时才设为 0.0.0.0'),
        DeclareLaunchArgument(
            'web_video_fps', default_value='20',
            description='面板视频帧率。mjpeg_relay 只发最新帧，调高不堆延迟'),
        DeclareLaunchArgument(
            'web_video_quality', default_value='55',
            description='面板视频 JPEG 质量（1-100），越低带宽越小、排队越少'),

        OpaqueFunction(function=_setup),
    ])
