"""深度相机 + YOLO 检测 + 语义障碍投影 一键启动。

分工（谁都不越界）：
  astra_camera            -> /camera/color/image_raw、/camera/color/camera_info、
                             /camera/depth/points（配准后的纯 xyz 点云）
  vision_node             -> /cerberus/detections（只做检测）
  byte_tracker_node       -> /cerberus/tracks（检测 + 稳定的 track_id）
  semantic_projection     -> /semantic_obstacles（检测框 + 深度 = 3D 障碍点）
  Nav2                    -> 消费 /semantic_obstacles 做避障决策

点云用纯 xyz（enable_point_cloud）而不是彩色点云（enable_colored_point_cloud）：
后者要在驱动里逐点查 rgb 图，640x480 每帧 307200 次，3 核板子上实测吃
66% CPU，会把底盘 /imu /odom 饿死。语义投影只用 xyz，不需要颜色。
depth_registration:=true 时驱动返回的是彩色内参，深度图也在彩色光学系，
所以 /camera/depth/points 依然是配准到彩色的。

三个开关默认都是 true，即「相机 + 检测 + 投影」一起起。只想看图像时
start_vision:=false，只想跑检测不开投影时 start_projection:=false。

运行中不需要重启也能改视觉：
  ros2 param set /cerberus_vision_cpp vision_enabled false
  ros2 service call /cerberus/vision/set_vision cerberus_msgs/srv/SetVision "{enabled: false}"

单独跑本文件时 TF 链缺 base_footprint -> camera_link（车体 URDF 没起），
所以默认额外发一条静态 TF；跑 bringup（cerberus_description 已提供
camera_link）时加 publish_mount_tf:=false 避免重复发布。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    vision_share = get_package_share_directory('cerberus_vision_cpp')
    astra_share = get_package_share_directory('astra_camera')

    params_file = LaunchConfiguration('projection_params_file')
    vision_params_file = LaunchConfiguration('vision_params_file')
    tracker_params_file = LaunchConfiguration('tracker_params_file')
    color_topic = LaunchConfiguration('color_image_topic')

    # 相机：必须开硬件深度配准（D2C），否则点云和彩色图对不上。
    # 只开纯 xyz 点云（enable_point_cloud），关掉彩色点云（省 CPU，
    # 彩色点云要逐点填 307200 个 rgb，3 核板子上是最大单体开销）。
    camera = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(astra_share, 'launch', 'astro_pro_plus.launch.xml')),
        launch_arguments={
            'depth_registration': 'true',
            'enable_point_cloud': 'true',
            'enable_colored_point_cloud': 'false',
            'enable_ir': 'false',
            'color_width': '640',
            'color_height': '480',
            'color_fps': LaunchConfiguration('color_fps'),
            'depth_width': '640',
            'depth_height': '480',
            'depth_fps': LaunchConfiguration('depth_fps'),
            'publish_tf': 'true',
        }.items(),
        condition=IfCondition(LaunchConfiguration('start_camera')),
    )

    # vision_node 只订阅彩色图，不再自己开 V4L2：同一路 UVC 不能两边抢。
    # params_file 必须显式传，否则子 launch 会用自己的默认值把上一层的
    # 参数覆盖掉（bringup 里踩过这个坑）。
    vision = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(vision_share, 'launch', 'vision.launch.py')),
        launch_arguments={
            'params_file': vision_params_file,
            'start_camera': 'false',
            'input_topic': color_topic,
        }.items(),
        condition=IfCondition(LaunchConfiguration('start_vision')),
    )

    projection = Node(
        package='cerberus_vision_cpp',
        executable='semantic_projection_node',
        name='semantic_projection',
        parameters=[params_file],
        output='screen',
        condition=IfCondition(LaunchConfiguration('start_projection')),
    )

    # ByteTrack：给检测框分配稳定 track_id。
    # 有了它，语义投影才能估速度把圆盘换成椭圆，follow_person 才能锁定目标。
    # 依赖 pip 包 supervision（pip3 install --no-deps supervision==0.30.0），
    # 没装时节点会自己报错退出并打印安装命令，不影响其他节点。
    tracker = Node(
        package='cerberus_vision_cpp',
        executable='byte_tracker_node',
        name='byte_tracker',
        parameters=[tracker_params_file],
        output='screen',
        condition=IfCondition(LaunchConfiguration('start_tracking')),
    )

    mount_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_mount_tf',
        arguments=[
            '--x', LaunchConfiguration('camera_x'),
            '--y', LaunchConfiguration('camera_y'),
            '--z', LaunchConfiguration('camera_z'),
            '--roll', LaunchConfiguration('camera_roll'),
            '--pitch', LaunchConfiguration('camera_pitch'),
            '--yaw', LaunchConfiguration('camera_yaw'),
            '--frame-id', 'base_footprint',
            '--child-frame-id', 'camera_link',
        ],
        condition=IfCondition(LaunchConfiguration('publish_mount_tf')),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'projection_params_file',
            default_value=os.path.join(
                vision_share, 'config', 'semantic_projection_params.yaml'),
            description='语义投影节点参数文件'),
        DeclareLaunchArgument(
            'vision_params_file',
            default_value=os.path.join(
                vision_share, 'config', 'vision_params.yaml'),
            description='vision_node 参数文件'),
        DeclareLaunchArgument(
            'tracker_params_file',
            default_value=os.path.join(
                vision_share, 'config', 'tracker_params.yaml'),
            description='ByteTrack 跟踪节点参数文件'),
        DeclareLaunchArgument(
            'color_image_topic', default_value='/camera/color/image_raw',
            description='vision_node 订阅的彩色图话题'),
        DeclareLaunchArgument(
            'color_fps', default_value='30',
            description='彩色帧率。【必须是 30】本相机 UVC 只支持 640x480@30，'
                        '其他值会让驱动 Invalid mode 后段错误退出。'
                        '要降 CPU 请调 infer_interval，不要降帧率'),
        DeclareLaunchArgument(
            'depth_fps', default_value='30',
            description='深度帧率。本设备深度也只有 640x480@30，'
                        '写其他值会被静默回退到 30'),
        DeclareLaunchArgument('start_camera', default_value='true'),
        DeclareLaunchArgument('start_vision', default_value='true'),
        DeclareLaunchArgument('start_projection', default_value='true'),
        DeclareLaunchArgument('start_tracking', default_value='true'),
        DeclareLaunchArgument(
            'publish_mount_tf', default_value='true',
            description='独立运行时补 base_footprint -> camera_link；'
                        'bringup 里跑请设为 false'),
        # 相机安装位置（与 cerberus.urdf.xacro 里的 camera_* property 一致）。
        # 已改到车体左右中线（y=0），离地高度由 150mm 降至 135mm。
        DeclareLaunchArgument('camera_x', default_value='0.1305'),
        DeclareLaunchArgument('camera_y', default_value='0.0'),
        DeclareLaunchArgument('camera_z', default_value='0.135'),
        DeclareLaunchArgument('camera_roll', default_value='0.0'),
        DeclareLaunchArgument('camera_pitch', default_value='0.0'),
        DeclareLaunchArgument('camera_yaw', default_value='0.0'),
        camera,
        vision,
        projection,
        tracker,
        mount_tf,
    ])
