#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""语义障碍投影节点：把 YOLO 检测框 + 深度点云合成 3D 障碍点云。

职责边界（只做一件事）：
  - 不做检测（cerberus_vision/vision_node 做）
  - 不做跟踪（cerberus_vision/byte_tracker_node 做，输出 /cerberus/tracks）
  - 不做避障决策（Nav2 做）
  - 不直接发 /cmd_vel（底盘做）

链路：
  /camera/color/image_raw       -> vision_node        -> /cerberus/detections
  /cerberus/detections          -> byte_tracker_node  -> /cerberus/tracks
  /camera/depth/points          -> 本节点  }          -> /semantic_obstacles
  /camera/color/camera_info     -> 本节点  }

算法：
  1. 点云逐点投影回图像平面（用 camera_info 的 fx/fy/cx/cy），落在检测框内的点
     就是该目标的深度采样。
  2. 取近端分位数（默认 15%）作为目标表面距离，只保留该距离 + depth_band 以内的
     点，把框里带进来的背景（墙、柜子）剔掉。
  3. 表面点转到 base_frame，按高度裁掉地面和天花板，作为真实几何发布。
  4. 再按类别在目标 xy 处铺一片地面足迹，补上「相机看不到的部分」
     （椅子底座、人腿之间的空档）。这才是解决 19cm 激光平面看不见低处障碍的关键。
     有 track_id 且估出速度时，足迹是沿速度方向拉伸的椭圆（见 _footprint_block）。

为什么圆盘要铺在地面而不是目标实际高度：
  2D 代价地图只关心俯视占据，圆盘铺在 disc_height（默认 0.10m）既能过
  min_obstacle_height 过滤，又不会因为目标只被看到上半身而漏标。
"""

import math

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from cerberus_msgs.msg import DetectionArray


def _points_qos() -> QoSProfile:
    """点云订阅用 best_effort：30Hz 深度图不需要重传，只要最新一帧。"""
    return QoSProfile(
        depth=1,
        history=HistoryPolicy.KEEP_LAST,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


def _quaternion_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """四元数 -> 3x3 旋转矩阵。"""
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=np.float64,
    )


def _cloud_xyz(message: PointCloud2):
    """把 PointCloud2 直接解析成 (N,3) float32，不做逐点 Python 循环。

    /camera/depth/points 是 640x480 = 307200 点，用
    sensor_msgs_py.point_cloud2.read_points 逐点遍历在 3 核板上会直接卡死，
    所以这里按 point_step / offset 组一个结构化 dtype，交给 numpy 一次性映射。
    无效深度驱动发的是 NaN（point_cloud_xyz 的 range_max 默认 0），后面按
    np.isfinite 过滤。
    """
    field_offsets = {field.name: field.offset for field in message.fields}
    missing = [name for name in ('x', 'y', 'z') if name not in field_offsets]
    if missing:
        return None

    dtype = np.dtype(
        {
            'names': ['x', 'y', 'z'],
            'formats': [np.float32, np.float32, np.float32],
            'offsets': [field_offsets['x'], field_offsets['y'], field_offsets['z']],
            'itemsize': message.point_step,
        }
    )

    total = message.width * message.height
    if total == 0:
        return None

    buffer = memoryview(message.data)
    row_bytes = message.width * message.point_step
    if message.height <= 1 or message.row_step == row_bytes:
        rows = np.ndarray(shape=(total,), dtype=dtype, buffer=buffer)
    else:
        # 行尾有填充字节的少见情况：逐行映射到连续缓冲区
        rows = np.empty(shape=(total,), dtype=dtype)
        for index in range(message.height):
            start = index * message.row_step
            rows[index * message.width:(index + 1) * message.width] = np.ndarray(
                shape=(message.width,),
                dtype=dtype,
                buffer=buffer,
                offset=start,
            )

    points = np.empty((total, 3), dtype=np.float32)
    points[:, 0] = rows['x']
    points[:, 1] = rows['y']
    points[:, 2] = rows['z']
    return points


def _make_cloud(frame_id: str, stamp, points: np.ndarray) -> PointCloud2:
    """组装 xyz 点云。手工打包而不是用 create_cloud_xyz32：空数组走
    unstructured_to_structured 在部分 numpy 版本上会报错，而“没检测到目标”
    恰恰是要发空云把旧标记清掉的常见路径。"""
    points = np.ascontiguousarray(points, dtype=np.float32)
    message = PointCloud2()
    message.header = Header()
    message.header.stamp = stamp
    message.header.frame_id = frame_id
    message.height = 1
    message.width = int(points.shape[0])
    message.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    message.is_bigendian = False
    message.point_step = 12
    message.row_step = 12 * message.width
    message.is_dense = True
    message.data = points.tobytes()
    return message


class SemanticProjectionNode(Node):
    def __init__(self):
        super().__init__('semantic_projection')

        self.detections_topic = self.declare_parameter(
            'detections_topic', '/cerberus/detections').value
        # 用配准后的纯 xyz 点云（不是彩色点云）：本节点只用 xyz，
        # 彩色点云会多花驱动 20%+ CPU 去逐点填 rgb。
        # depth_registration:=true 时它已在彩色光学系，且 camera_info 是彩色内参。
        self.pointcloud_topic = self.declare_parameter(
            'pointcloud_topic', '/camera/depth/points').value
        # 【2026-11-05】深度来源默认改成深度图（image），不再用点云（cloud）。
        #
        # 原因：/camera/depth/points 是 640x480=307200 点，单帧 4.92MB，
        # 即使驱动已把频率压到 2.5Hz 也要占 12.3MB/s 的 DDS 带宽，
        # 并把 astra_camera 挤到 57% CPU，连带彩色流掉到 11Hz、深度流掉到
        # 4Hz —— 视觉检测实际只剩 2.8Hz，跟随就卡。
        #
        # 而本节点只需要「检测框内」的点：depth_registration:=true 时深度图
        # 已经配准到彩色光学系、像素与彩色图一一对应，直接裁 ROI 比解析整帧
        # 点云快两个数量级；深度图 21Hz 也比点云 2.5Hz 新得多，障碍更及时。
        #
        # 回退：depth_source:=cloud（此时需要 enable_point_cloud:=true）
        self.depth_source = str(
            self.declare_parameter('depth_source', 'image').value).strip().lower()
        if self.depth_source not in ('image', 'cloud'):
            raise ValueError(
                "depth_source must be 'image' or 'cloud', got %r"
                % self.depth_source)
        self.depth_topic = self.declare_parameter(
            'depth_topic', '/camera/depth/image_raw').value
        # 16UC1 单位换算：0.001 = 毫米转米（与 follow_person 同名参数一致）
        self.depth_units = float(
            self.declare_parameter('depth_units', 0.001).value)
        self.camera_info_topic = self.declare_parameter(
            'camera_info_topic', '/camera/color/camera_info').value
        self.output_topic = self.declare_parameter(
            'output_topic', '/semantic_obstacles').value
        # 静态类别专用话题。全局代价地图订阅这一条而不是 /semantic_obstacles：
        # 全局 costmap 只有 1Hz，人一进全局图就会导致每帧重规划、路径抖动；
        # 而椅子这类「不动但可能被挪走」的目标正是全局规划必须看得见的。
        # 置空表示不发布（省 DDS）。
        self.static_output_topic = str(self.declare_parameter(
            'static_output_topic',
            '/semantic_obstacles_static').value).strip()
        # 输出坐标系。必须是「x 朝前、y 朝左、z 朝上」的车体系，
        # 否则 disc_height 就失去了“离地高度”的含义。
        self.base_frame = self.declare_parameter(
            'base_frame', 'base_footprint').value
        self.tf_timeout = float(self.declare_parameter('tf_timeout', 0.05).value)
        # 发布时把时间戳往前推一点：代价地图的 ObservationBuffer 要求
        # “点云时间戳对应的 TF 已经存在”，而深度帧时间戳往往比最近一帧
        # odom->base_footprint 新 0~50ms，直接用它会被 tf2 判成外插而丢掉整帧。
        self.stamp_delay = float(self.declare_parameter('stamp_delay', 0.05).value)

        self.process_rate = float(self.declare_parameter('process_rate', 10.0).value)
        self.min_range = float(self.declare_parameter('min_range', 0.30).value)
        self.max_range = float(self.declare_parameter('max_range', 6.0).value)
        self.min_points = int(self.declare_parameter('min_points', 12).value)
        # 目标表面距离取近端分位数，再只保留 < 表面 + depth_band 的点，
        # 用来把检测框里带进来的背景剔掉。
        self.near_percentile = float(
            self.declare_parameter('near_percentile', 15.0).value)
        self.depth_band = float(self.declare_parameter('depth_band', 0.60).value)
        # 检测结果有效期：vision_node 停了以后不能让旧框一直标在地图上。
        self.detection_timeout = float(
            self.declare_parameter('detection_timeout', 2.0).value)
        # 【2026-11-10】检测保持时间。YOLO 10~15Hz，本节点 4Hz 输出：
        # 只取「最新一帧检测」时，只要碰上 YOLO 偶尔漏检的那一帧，
        # 整帧就发空点云 -> 代价地图在 0 / 几千点之间闪，DWB 跟着抖。
        # 空帧时短暂沿用最近一次非空结果（默认 0.4s），超时才真正清空。
        self.detection_hold = float(
            self.declare_parameter('detection_hold', 0.4).value)
        # ===== 语义增强：置信度与跟踪一致性 =====
        # 低于 low_confidence 的检测不当致命障碍：包络按 low_confidence_margin_scale
        # 缩小，只占中等代价区域。误检（tv monitor / chair 误识）不会把过道整块吃掉。
        self.low_confidence = float(
            self.declare_parameter('low_confidence', 0.55).value)
        self.low_confidence_margin_scale = float(
            self.declare_parameter('low_confidence_margin_scale', 0.6).value)
        # 同一 track_id 连续出现多少帧才允许投影。单帧误检不进代价地图，
        # 代价是目标出现后晚 2~3 帧（约 0.2~0.3s）才被避让。
        self.track_min_hits = int(
            self.declare_parameter('track_min_hits', 3).value)

        # ===== 跟踪输入（cerberus_vision/byte_tracker_node）=====
        # 有 track_id 才能把同一目标的多帧 3D 位置串起来估速度，
        # 从而把固定圆盘换成沿速度拉伸的椭圆。跟踪节点没起来时
        # 自动退回 detections_topic（此时只有圆盘，功能不退化）。
        self.tracks_topic = self.declare_parameter(
            'tracks_topic', '/cerberus/tracks').value
        self.tracks_timeout = float(
            self.declare_parameter('tracks_timeout', 1.0).value)

        # ===== 时变椭圆 =====
        # 半短轴沿用 margin_*（安全包络），半长轴 = 包络 + 速度 × 半个时域，
        # 椭圆中心前移半个时域，覆盖「现在 -> v*T 之后」而不是前后各一半。
        self.ellipse_enabled = bool(
            self.declare_parameter('ellipse_enabled', True).value)
        # 预测时域（s）。0.9 覆盖 1m/s 的人走 0.9m；
        # 太大 -> 预测区跑到激光盲区外、代价地图窗口(3m)边缘；
        # 太小 -> 等于没预测。
        self.ellipse_horizon = float(
            self.declare_parameter('ellipse_horizon', 0.9).value)
        # 长轴上限。局部代价地图是 3x3m，半轴超过 1.4m 就会被窗口裁掉，
        # 裁掉后椭圆变成一条贴着窗口边的怪形状，DWB 反而更糊涂。
        self.ellipse_max_major = float(
            self.declare_parameter('ellipse_max_major', 1.40).value)
        # 低于这个速度就退回圆盘：站着不动的人没有“方向”，
        # 硬拉椭圆只会把方向噪声放大成错误占位。
        self.ellipse_min_speed = float(
            self.declare_parameter('ellipse_min_speed', 0.15).value)
        # 恒速估计的一阶低通系数（0.45 约 2~3 帧收敛）。
        # 不用卡尔曼：目标运动模型就是常速，检测框抖动靠低通足够，
        # 而卡尔曼的初始协方差没调好时前几帧速度会乱飞。
        self.velocity_alpha = float(
            self.declare_parameter('velocity_alpha', 0.45).value)
        # 米制速度限幅（m/s）。ID 串人时会瞬间算出几十 m/s 的假速度。
        self.velocity_clip = float(
            self.declare_parameter('velocity_clip', 2.0).value)

        self.publish_surface_points = bool(
            self.declare_parameter('publish_surface_points', True).value)
        self.surface_min_height = float(
            self.declare_parameter('surface_min_height', 0.02).value)
        self.surface_max_height = float(
            self.declare_parameter('surface_max_height', 1.80).value)
        self.surface_stride = int(
            self.declare_parameter('surface_stride', 2).value)

        self.disc_enabled = bool(self.declare_parameter('disc_enabled', True).value)
        self.disc_height = float(self.declare_parameter('disc_height', 0.10).value)
        self.point_spacing = float(
            self.declare_parameter('point_spacing', 0.10).value)
        # 【2026-11-10】单目地面兜底。
        # 实测深色椅面/网布/3m 外目标的深度回波几乎为 0（框内 0~2% 有效
        # 像素），这类目标会在点云里彻底消失，车直接碾上去。
        # 此时用检测框底边 + 相机高度按针孔模型估距离，照样铺地面足迹。
        self.mono_fallback = bool(
            self.declare_parameter('mono_fallback', True).value)
        # 相机光学中心离地高（m），与 URDF/launch 的 camera_z 一致
        self.camera_height = float(
            self.declare_parameter('camera_height', 0.135).value)
        # 框底边至少比地平线（v=cy）低这么多像素才可信；
        # 越接近地平线 Z = fy*h/(v-cy) 越发散，宁可不标也不要乱标。
        self.mono_min_below_px = float(
            self.declare_parameter('mono_min_below_px', 8.0).value)
        # 单目只在近距离可信：实测 2.1m 处框底边 18.5px 对应算出来 4.4m
        # （真值 3.56m，误差 25%），距离越远误差越大。超过这个距离直接放弃，
        # 把这块交给深度/后续激光（宁可不标，也不要把圆盘铺到错的格子上）。
        self.mono_max_range = float(
            self.declare_parameter('mono_max_range', 2.5).value)

        # 按类别膨胀半径。person 1.0 / bicycle|car 0.7 / 其他 0.5。
        self.margin_person = float(self.declare_parameter('margin_person', 1.0).value)
        self.margin_bicycle = float(
            self.declare_parameter('margin_bicycle', 0.7).value)
        self.margin_car = float(self.declare_parameter('margin_car', 0.7).value)
        self.margin_default = float(
            self.declare_parameter('margin_default', 0.5).value)
        # 【2026-11-10】静态类别的补洞半径。
        # 椅子/矮箱的真实几何由 surface points 提供（相机实际看到的底座、
        # 顶面），这个圆盘只用来补「腿之间、被挡住的那一小块」。
        # 原来静态类沿用 margin_default=0.5，等于把 0.4m 见方的底座铺成
        # 1m 直径的圆，面积虚胖 4~6 倍：窄处直接堵路，一旦进全局代价地图
        # 还会把过道永久吃掉。
        self.margin_static = float(
            self.declare_parameter('margin_static', 0.18).value)
        # 允许使用「时变椭圆」的类别白名单。只有真正会走动的目标才配得上
        # 速度方向；椅子也会被 ByteTrack 跟踪，track_id 抖动时偶尔算出
        # 0.2m/s，就会给它拉出一根随机方向的长条。用白名单把这条路堵死。
        # 室外要加 car/motorbike/bus/truck，在 yaml 里直接加即可。
        raw_classes = self.declare_parameter(
            'ellipse_classes', ['person', 'bicycle']).value
        if isinstance(raw_classes, str):
            raw_classes = raw_classes.replace(',', ' ').split()
        self.ellipse_classes = {
            str(name).strip().lower() for name in raw_classes
            if str(name).strip()}
        # 「静态但可能被挪走」的类别：只进 /semantic_obstacles_static（全局图）。
        # 与 ellipse_classes 互斥——会动的目标不进全局，静止的目标不拉椭圆。
        # 改类别只需改 yaml，不用动代码；名字要和 COCO 的 class_name 一致。
        raw_static = self.declare_parameter(
            'static_classes',
            ['chair', 'couch', 'bench', 'suitcase', 'backpack',
             'dining table', 'potted plant']).value
        if isinstance(raw_static, str):
            raw_static = raw_static.replace(',', ' ').split()
        self.static_classes = {
            str(name).strip().lower() for name in raw_static
            if str(name).strip()}
        self.max_objects = int(self.declare_parameter('max_objects', 8).value)

        if self.process_rate <= 0.0:
            raise ValueError('process_rate must be positive')
        if self.max_range <= self.min_range:
            raise ValueError('max_range must be greater than min_range')
        if self.point_spacing <= 0.0:
            raise ValueError('point_spacing must be positive')
        if self.surface_stride < 1:
            raise ValueError('surface_stride must be at least 1')

        if 'optical' in self.base_frame:
            self.get_logger().warn(
                f'base_frame="{self.base_frame}" 是光学坐标系（z 朝前、y 朝下），'
                'disc_height / surface_*_height 这两组“高度”参数会失去意义。'
                '正式使用请改回 base_footprint。')

        self.camera_info = None
        self._intrinsics_logged = False
        self._tf_warned = False
        self._cloud = None
        self._detections = None
        self._sequence = 0
        # 深度图路线（depth_source:=image）的状态
        self._depth_img = None
        self._depth_stamp = None
        self._depth_frame = ''
        self._depth_sequence = 0
        self._processed_depth = 0
        self._depth_warned = False
        self._depth_timeout_warned = False
        self._processed_sequence = 0
        self._empty_warned = False
        self._cloud_warned = False
        self._start_time = self.get_clock().now()
        self._disc_cache = {}
        # (major, minor, 角度桶) -> 椭圆采样点；角度量化为 15°，
        # 避免每帧重建几百个点（速度方向每帧都在微调）
        self._ellipse_cache = {}
        # 跟踪话题的最新一帧（DetectionArray，带 track_id）
        self._tracks = None
        self._tracks_stamp = None
        # track_id -> (stamp_s, x, y, vx, vy)，车体系恒速估计
        self._track_motion = {}
        # track_id -> 连续出现帧数，用于过滤单帧误检（track_min_hits）
        self._track_hits = {}
        # 最近一次「非空」检测及其到达时刻，供 detection_hold 使用
        self._last_detections = None
        self._last_detections_at = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            CameraInfo, self.camera_info_topic, self._on_camera_info,
            QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE))
        self.create_subscription(
            DetectionArray, self.detections_topic, self._on_detections, 10)
        self.create_subscription(
            DetectionArray, self.tracks_topic, self._on_tracks, 10)
        if self.depth_source == 'image':
            self.create_subscription(
                Image, self.depth_topic, self._on_depth, _points_qos())
        else:
            self.create_subscription(
                PointCloud2, self.pointcloud_topic, self._on_cloud,
                _points_qos())

        self.publisher = self.create_publisher(PointCloud2, self.output_topic, 10)
        # 静态子集话题。没有订阅者时 rclpy 仍会序列化，但这里只有几百个点，
        # 比让全局图订阅全量（含人）代价小得多。
        self.static_publisher = None
        if self.static_output_topic:
            self.static_publisher = self.create_publisher(
                PointCloud2, self.static_output_topic, 10)
        self.create_timer(1.0 / self.process_rate, self._process)

        source = (f'image={self.depth_topic}'
                  if self.depth_source == 'image'
                  else f'cloud={self.pointcloud_topic}')
        static = (f'，静态子集 -> {self.static_output_topic}'
                  if self.static_publisher is not None else '，静态子集未发布')
        self.get_logger().info(
            'semantic projection started: detections=%s %s info=%s -> %s '
            '(base_frame=%s)%s'
            % (self.detections_topic, source,
               self.camera_info_topic, self.output_topic, self.base_frame,
               static))

    # ------------------------------------------------------------------ 回调

    def _on_camera_info(self, message: CameraInfo):
        self.camera_info = message
        if not self._intrinsics_logged:
            self._intrinsics_logged = True
            self.get_logger().info(
                'camera intrinsics: %dx%d fx=%.1f fy=%.1f cx=%.1f cy=%.1f'
                % (message.width, message.height, message.k[0], message.k[4],
                   message.k[2], message.k[5]))

    def _on_detections(self, message: DetectionArray):
        self._detections = message
        self._remember(message)

    def _on_tracks(self, message: DetectionArray):
        """ByteTrack 的输出：同一份检测，多了 track_id 与像素速度。"""
        self._tracks = message
        self._tracks_stamp = self.get_clock().now()
        self._remember(message, from_tracks=True)

    def _remember(self, message: DetectionArray, from_tracks: bool = False):
        """记住最近一次非空检测，供 detection_hold 沿用。

        from_tracks 时同时累计每个 track_id 的连续命中帧数，
        供 track_min_hits 过滤单帧误检（只看跟踪输出，不看原始检测）。
        """
        if message.detections:
            self._last_detections = message
            self._last_detections_at = self.get_clock().now()
        if not from_tracks:
            return
        for detection in message.detections:
            track_id = int(getattr(detection, 'track_id', 0) or 0)
            if track_id:
                self._track_hits[track_id] = (
                    self._track_hits.get(track_id, 0) + 1)

    def _on_cloud(self, message: PointCloud2):
        # 只保留最新一帧，处理端按 process_rate 取用；积压直接丢掉。
        self._cloud = message
        self._sequence += 1

    def _on_depth(self, message: Image):
        """收一帧深度图，只保最新。"""
        if message.encoding not in ('16UC1', 'mono16'):
            if not self._depth_warned:
                self._depth_warned = True
                self.get_logger().error(
                    f'{self.depth_topic} 编码是 {message.encoding}，期望 16UC1'
                    '（毫米）。语义投影需要真实深度，rgb8/bgr8 的调试图不能用。')
            return
        try:
            # step 可能大于 width*2（行尾 padding），先按 step 解再裁宽
            raw = np.frombuffer(message.data, dtype=np.uint16)
            img = raw.reshape(message.height, message.step // 2)
            img = img[:, :message.width]
        except Exception as exc:  # noqa: BLE001 - 编码异常不应带崩节点
            if not self._depth_warned:
                self._depth_warned = True
                self.get_logger().error(f'解析 {self.depth_topic} 失败：{exc}')
            return
        self._depth_img = img
        self._depth_stamp = message.header.stamp
        self._depth_frame = message.header.frame_id
        self._depth_sequence += 1

    # ------------------------------------------------------------------ 主循环

    def _process(self):
        if self.depth_source == 'image':
            self._process_from_image()
            return
        if self._sequence == self._processed_sequence:
            # 一直没收到点云：多半是话题名不对（驱动 remap 过），提示一次
            if not self._cloud_warned and self._sequence == 0:
                waited = (self.get_clock().now() - self._start_time).nanoseconds / 1e9
                if waited > 5.0:
                    self._cloud_warned = True
                    self.get_logger().warn(
                        f'5s 内没收到 {self.pointcloud_topic} 的点云。'
                        '请确认 astra_camera 已启动，且带 depth_registration:=true '
                        '和 enable_point_cloud:=true（彩色点云不算，本节点用 xyz）；'
                        '用 ros2 topic list | grep points 看实际话题名。')
            return
        cloud = self._cloud
        if cloud is None or self.camera_info is None:
            return
        self._processed_sequence = self._sequence

        detections = self._fresh_detections()
        if not detections:
            # 没检测到东西也要发空云，否则代价地图上会残留上一次的标记
            self._publish(cloud.header.stamp, np.zeros((0, 3), dtype=np.float32))
            return

        xyz = _cloud_xyz(cloud)
        if xyz is None:
            self._publish(cloud.header.stamp, np.zeros((0, 3), dtype=np.float32))
            self.get_logger().error(
                f'{self.pointcloud_topic} 缺少 x/y/z 字段，无法投影',
                throttle_duration_sec=10.0)
            return

        depth = xyz[:, 2]
        valid = np.isfinite(depth) & (depth > self.min_range) & (depth < self.max_range)
        valid_points = xyz[valid]
        if valid_points.shape[0] == 0:
            self._publish(cloud.header.stamp, np.zeros((0, 3), dtype=np.float32))
            return

        k = self.camera_info.k
        fx, fy, cx, cy = k[0], k[4], k[2], k[5]
        if fx <= 0.0 or fy <= 0.0:
            self.get_logger().warn(
                'camera_info 内参无效（fx/fy <= 0），跳过', throttle_duration_sec=10.0)
            return
        point_depth = valid_points[:, 2]
        pixel_u = fx * valid_points[:, 0] / point_depth + cx
        pixel_v = fy * valid_points[:, 1] / point_depth + cy

        transform = self._lookup_transform(cloud.header.frame_id, cloud.header.stamp)
        stamp_s = self._stamp_seconds(cloud.header.stamp)
        self._prune_tracks(stamp_s)

        blocks = []
        static_blocks = []
        summaries = []
        for detection in detections[:self.max_objects]:
            inside = (
                (pixel_u >= detection.x_min) & (pixel_u <= detection.x_max) &
                (pixel_v >= detection.y_min) & (pixel_v <= detection.y_max)
            )
            selected = valid_points[inside]
            if selected.shape[0] < self.min_points:
                continue

            # 只留近端那一层，去掉框里带进来的背景
            near = float(np.percentile(selected[:, 2], self.near_percentile))
            selected = selected[selected[:, 2] <= near + self.depth_band]
            if selected.shape[0] < self.min_points:
                continue

            center_cam = np.median(selected, axis=0).astype(np.float64)
            distance = float(np.linalg.norm(center_cam))

            if transform is None:
                # TF 未就绪：仍把距离打出来，方便排查，但不发错误的点
                summaries.append('%s@%.2fm(no-tf)' % (detection.class_name, distance))
                continue

            center_base = _apply(transform, center_cam.reshape(1, 3))[0]
            margin = self._footprint_radius(detection)
            static = self._is_static(detection.class_name)

            if self.disc_enabled:
                block = self._footprint_block(detection, center_base, stamp_s)
                if block.shape[0] > 0:
                    blocks.append(block)
                    if static:
                        static_blocks.append(block)

            if self.publish_surface_points:
                surface = _apply(transform, selected.astype(np.float64))
                keep = (
                    (surface[:, 2] >= self.surface_min_height) &
                    (surface[:, 2] <= self.surface_max_height)
                )
                surface = surface[keep]
                if surface.shape[0] > 0:
                    sampled = surface[::self.surface_stride].astype(np.float32)
                    blocks.append(sampled)
                    if static:
                        static_blocks.append(sampled)

            summaries.append(
                '%s@%.2fm xy=(%.2f,%.2f) r=%.2f'
                % (detection.class_name, distance,
                   center_base[0], center_base[1], margin))

        if blocks:
            points = np.concatenate(blocks, axis=0)
        else:
            points = np.zeros((0, 3), dtype=np.float32)

        if summaries:
            self.get_logger().info(
                'semantic: %s -> %d pts' % (' | '.join(summaries), points.shape[0]),
                throttle_duration_sec=1.0)
        elif points.shape[0] == 0 and not self._empty_warned:
            self._empty_warned = True
            self.get_logger().info(
                'semantic: 检测框内没有足够的有效深度点（目标太近/太远，或点云'
                '没做 depth_registration），本次不发障碍')

        static_points = (np.concatenate(static_blocks, axis=0)
                         if static_blocks else
                         np.zeros((0, 3), dtype=np.float32))
        self._publish(cloud.header.stamp, points, static_points)

    def _process_from_image(self):
        """深度图路线：直接裁检测框 ROI，再反投影成相机光学系 3D 点。

        比点云路线省掉整帧 307200 点的解析和「3D 反推像素」，
        只处理检测框内的像素（通常几千个），快两个数量级；
        深度图也只有 0.61MB/帧，是点云 4.92MB 的 1/8。

        depth_registration:=true 时深度图已配准到彩色光学系，
        且 camera_info 给的是彩色内参，所以 (u,v,d) 反投影出来的点
        与点云路线里的 xyz 处在同一坐标系，后续 TF 投影完全一致。
        """
        if self._depth_sequence == self._processed_depth:
            if not self._depth_timeout_warned and self._depth_sequence == 0:
                waited = (
                    self.get_clock().now() - self._start_time).nanoseconds / 1e9
                if waited > 5.0:
                    self._depth_timeout_warned = True
                    self.get_logger().warn(
                        f'5s 内没收到 {self.depth_topic} 的深度图。'
                        '请确认 astra_camera 已启动且带 depth_registration:=true；'
                        '用 ros2 topic list | grep depth 看实际话题名。')
            return
        img = self._depth_img
        stamp = self._depth_stamp
        frame = self._depth_frame
        if img is None or stamp is None or self.camera_info is None:
            return
        self._processed_depth = self._depth_sequence
        stamp_s = self._stamp_seconds(stamp)
        self._prune_tracks(stamp_s)

        detections = self._fresh_detections()
        if not detections:
            # 没检测到东西也要发空云，否则代价地图上会残留上一次的标记。
            # 空云要同时发给静态话题：全局图只订它，不带空包就会一直留着旧椅子
            empty = np.zeros((0, 3), dtype=np.float32)
            self._publish(stamp, empty, empty)
            return

        k = self.camera_info.k
        fx, fy, cx, cy = k[0], k[4], k[2], k[5]
        if fx <= 0.0 or fy <= 0.0:
            self.get_logger().warn(
                'camera_info 内参无效（fx/fy <= 0），跳过',
                throttle_duration_sec=10.0)
            return

        transform = self._lookup_transform(frame, stamp)
        height, width = img.shape[:2]
        # 先换算成原始整数单位再比较，避免整幅 ROI 转 float 的开销
        lo = int(self.min_range / self.depth_units)
        hi = int(self.max_range / self.depth_units)

        blocks = []
        static_blocks = []
        summaries = []
        for detection in detections[:self.max_objects]:
            u0 = max(0, int(math.floor(detection.x_min)))
            u1 = min(width - 1, int(math.ceil(detection.x_max)))
            v0 = max(0, int(math.floor(detection.y_min)))
            v1 = min(height - 1, int(math.ceil(detection.y_max)))
            if u1 <= u0 or v1 <= v0:
                continue
            roi = img[v0:v1 + 1, u0:u1 + 1]
            valid = (roi >= lo) & (roi <= hi)
            selected = None
            if int(valid.sum()) >= self.min_points:
                vs, us = np.nonzero(valid)
                z = roi[valid].astype(np.float32) * np.float32(
                    self.depth_units)
                x = ((us.astype(np.float32) + u0 - np.float32(cx))
                     * z / np.float32(fx))
                y = ((vs.astype(np.float32) + v0 - np.float32(cy))
                     * z / np.float32(fy))
                candidate = np.stack([x, y, z], axis=1)
                # 只留近端那一层，去掉框里带进来的背景（判据与点云路线一致）
                near = float(np.percentile(
                    candidate[:, 2], self.near_percentile))
                candidate = candidate[candidate[:, 2] <= near + self.depth_band]
                if candidate.shape[0] >= self.min_points:
                    selected = candidate

            # 深度回波不足（深色/网面/太远/玻璃）：走单目地面兜底。
            mono = selected is None
            if mono:
                center_cam = self._mono_center(detection, fx, fy, cx, cy)
                if center_cam is None:
                    summaries.append('%s@no-depth' % detection.class_name)
                    continue
            else:
                center_cam = np.median(selected, axis=0).astype(np.float64)

            distance = float(np.linalg.norm(center_cam))
            if transform is None:
                summaries.append(
                    '%s@%.2fm(no-tf)' % (detection.class_name, distance))
                continue

            center_base = _apply(transform, center_cam.reshape(1, 3))[0]
            margin = self._footprint_radius(detection)
            static = self._is_static(detection.class_name)

            if self.disc_enabled:
                block = self._footprint_block(detection, center_base, stamp_s)
                if block.shape[0] > 0:
                    blocks.append(block)
                    if static:
                        static_blocks.append(block)

            # 单目兜底没有真实表面点，只发地面足迹
            if self.publish_surface_points and not mono:
                surface = _apply(transform, selected.astype(np.float64))
                keep = (
                    (surface[:, 2] >= self.surface_min_height) &
                    (surface[:, 2] <= self.surface_max_height)
                )
                surface = surface[keep]
                if surface.shape[0] > 0:
                    sampled = surface[::self.surface_stride].astype(np.float32)
                    blocks.append(sampled)
                    if static:
                        static_blocks.append(sampled)

            summaries.append(
                '%s@%.2fm xy=(%.2f,%.2f) r=%.2f%s'
                % (detection.class_name, distance,
                   center_base[0], center_base[1], margin,
                   '(mono)' if mono else ''))

        if blocks:
            points = np.concatenate(blocks, axis=0)
        else:
            points = np.zeros((0, 3), dtype=np.float32)

        if summaries:
            self.get_logger().info(
                'semantic: %s -> %d pts'
                % (' | '.join(summaries), points.shape[0]),
                throttle_duration_sec=1.0)
        elif points.shape[0] == 0 and not self._empty_warned:
            self._empty_warned = True
            self.get_logger().info(
                'semantic: 检测框内没有足够的有效深度点（目标太近/太远），'
                '本次不发障碍')

        static_points = (np.concatenate(static_blocks, axis=0)
                         if static_blocks else
                         np.zeros((0, 3), dtype=np.float32))
        self._publish(stamp, points, static_points)

    # ------------------------------------------------------------------ 工具

    def _fresh_detections(self):
        """取最新一帧检测。优先用带 track_id 的跟踪结果。

        跟踪节点（cerberus_vision/byte_tracker_node）没启动时，
        /cerberus/tracks 一直没数据，这里自动退回 /cerberus/detections，
        只是拿不到速度，圆盘退化为原来的固定圆。
        """
        message = None
        if self._tracks is not None and self._tracks.detections:
            age = 0.0
            if self._tracks_stamp is not None:
                age = (self.get_clock().now()
                       - self._tracks_stamp).nanoseconds * 1e-9
            if age <= self.tracks_timeout:
                message = self._tracks
        if message is None:
            message = self._detections
        if message is None or not message.detections:
            # 【2026-11-10】空帧不立即清空：短暂沿用最近一次非空结果。
            # 否则 YOLO 偶尔漏检一帧就发一次空点云，表现为
            # 「width 一会 0 一会几千」，代价地图与 DWB 都跟着抖。
            held = self._last_detections
            held_age = float('inf')
            if held is not None and self._last_detections_at is not None:
                held_age = (self.get_clock().now()
                            - self._last_detections_at).nanoseconds * 1e-9
            if held is not None and held_age <= self.detection_hold:
                message = held
            else:
                return []
        if message is None or not message.detections:
            return []
        stamp = message.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            return self._stable_detections(message.detections)
        age = (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds * 1e-9
        if age > self.detection_timeout:
            return []
        return self._stable_detections(message.detections)

    def _stable_detections(self, detections):
        """过滤掉还没通过 track_min_hits 的新轨迹，降低单帧误检的占位。

        track_id=0（跟踪节点没起或目标未关联）的检测不过滤，否则
        没装 ByteTrack 时整套语义避障会直接失效。
        """
        if self.track_min_hits <= 1:
            return list(detections)
        stable = []
        for detection in detections:
            track_id = int(getattr(detection, 'track_id', 0) or 0)
            if track_id == 0:
                stable.append(detection)
                continue
            if self._track_hits.get(track_id, 0) >= self.track_min_hits:
                stable.append(detection)
        return stable

    def _is_static(self, class_name: str) -> bool:
        """是否属于「静态但可被挪走」的类别（进全局代价地图的子集）。"""
        return str(class_name).strip().lower() in self.static_classes

    def _margin_for(self, class_name: str) -> float:
        if class_name == 'person':
            return self.margin_person
        if class_name == 'bicycle':
            return self.margin_bicycle
        if class_name in ('car', 'motorbike', 'bus', 'truck'):
            return self.margin_car
        return self.margin_default

    def _ellipse_allowed(self, class_name: str) -> bool:
        """只有白名单内的类别允许用椭圆（人流/车流）。"""
        return str(class_name).strip().lower() in self.ellipse_classes

    def _footprint_radius(self, detection) -> float:
        """足迹半径：会动的类按安全包络，静态类只补遮挡缺口。

        静态类的真实几何由 surface points 提供（相机看到的椅子底座、矮箱
        顶面），所以这里只需要一个小圆盘把「腿之间 / 被前面物体挡住的那块」
        填上。用大半径会把虚胖面积也带进代价地图。

        置信度低于 low_confidence 时整体收缩，避免误检把过道整块吃掉。
        """
        if self._ellipse_allowed(detection.class_name):
            radius = self._margin_for(detection.class_name)
        else:
            radius = self.margin_static
        return radius * self._confidence_scale(detection)

    def _confidence_scale(self, detection) -> float:
        """低置信度检测的包络收缩系数；高置信度返回 1.0。"""
        confidence = float(getattr(detection, 'confidence', 1.0))
        if confidence >= self.low_confidence:
            return 1.0
        return self.low_confidence_margin_scale

    def _mono_center(self, detection, fx, fy, cx, cy):
        """深度缺失时的单目地面兜底：用检测框底边 + 相机高度估距离。

        针孔模型下，地面点（相机光学系 y 朝下，地面 y = +camera_height）
        投影到 v = cy + fy * camera_height / Z，所以
            Z = fy * camera_height / (v_bottom - cy)
        只在该值落在 [min_range, max_range] 内时才采纳；贴地平线时 Z 发散，
        所以要求底边至少比 cy 低 mono_min_below_px 像素。

        误差来源：目标不是贴地的（椅子腿悬空、人抬脚）、相机 pitch 未标定。
        实测 1~2.5m 内误差约 ±0.3m，所以只用小半径圆盘，不用椭圆。
        """
        if not self.mono_fallback or fx <= 0.0 or fy <= 0.0:
            return None
        below = float(detection.y_max) - cy
        if below < self.mono_min_below_px:
            return None
        distance = fy * self.camera_height / below
        if not self.min_range <= distance <= min(self.max_range,
                                                 self.mono_max_range):
            return None
        u = 0.5 * (float(detection.x_min) + float(detection.x_max))
        return np.array(
            [(u - cx) * distance / fx, self.camera_height, distance],
            dtype=np.float64)

    def _disc_points(self, radius: float) -> np.ndarray:
        """预生成半径 radius 的地面圆盘采样点（按 point_spacing 铺满）。"""
        if radius <= 0.0:
            return np.zeros((0, 2), dtype=np.float64)
        cached = self._disc_cache.get(radius)
        if cached is not None:
            return cached

        rings = max(1, int(math.ceil(radius / self.point_spacing)))
        chunks = [np.zeros((1, 2), dtype=np.float64)]
        for ring in range(1, rings + 1):
            ring_radius = radius * ring / rings
            count = max(
                6, int(math.ceil(2.0 * math.pi * ring_radius / self.point_spacing)))
            angles = np.linspace(0.0, 2.0 * math.pi, count, endpoint=False)
            chunks.append(
                np.stack(
                    [ring_radius * np.cos(angles), ring_radius * np.sin(angles)],
                    axis=1))
        points = np.concatenate(chunks, axis=0)
        self._disc_cache[radius] = points
        return points

    @staticmethod
    def _stamp_seconds(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def _velocity_for(self, detection, center_base, stamp_s):
        """按 track_id 估车体系恒速，返回 (vx, vy)；还不确定时返回 None。

        为什么不用卡尔曼：目标运动模型就是常速，两次观测差分加一阶低通
        足够压住检测框抖动，也没有「初始协方差设错 -> 前几帧速度乱飞」的坑。
        supervision 的卡尔曼是像素系 (x,y,a,h)，只服务框外推，换不出米制速度，
        所以这里必须用深度反投影后的 3D 位置自己算。
        """
        track_id = int(getattr(detection, 'track_id', 0) or 0)
        if track_id == 0 or stamp_s <= 0.0:
            return None
        previous = self._track_motion.get(track_id)
        vx = vy = 0.0
        usable = False
        if previous is not None:
            last_stamp, last_x, last_y, last_vx, last_vy = previous
            dt = stamp_s - last_stamp
            if 0.03 < dt < 1.5:
                limit = self.velocity_clip
                measured_x = _clip((center_base[0] - last_x) / dt, limit)
                measured_y = _clip((center_base[1] - last_y) / dt, limit)
                alpha = self.velocity_alpha
                vx = last_vx + alpha * (measured_x - last_vx)
                vy = last_vy + alpha * (measured_y - last_vy)
                usable = True
            # 间隔过长（丢帧/切模式）：旧差分没意义，清零重新起算
        self._track_motion[track_id] = (
            stamp_s, float(center_base[0]), float(center_base[1]), vx, vy)
        return (vx, vy) if usable else None

    def _prune_tracks(self, stamp_s: float):
        """清掉超过 3s 没更新的轨迹，否则长时运行会一直涨内存。"""
        if len(self._track_motion) < 32:
            return
        for track_id in [
                key for key, value in self._track_motion.items()
                if stamp_s - value[0] > 3.0]:
            del self._track_motion[track_id]
            self._track_hits.pop(track_id, None)

    def _ellipse_points(self, major: float, minor: float,
                        heading: float) -> np.ndarray:
        """沿 heading 方向拉伸的椭圆采样点（局部系，中心在原点，返回 (N,2)）。

        采样密度必须跟着弧长走：长短轴差 3 倍时，等角度采样会让长轴两端的
        点隔开 20cm，代价地图上就留出能钻过去的缝。用 Ramanujan 周长近似
        按弧长分配点数，保证任意位置点距都 <= point_spacing。
        """
        if major <= 0.0 or minor <= 0.0:
            return np.zeros((0, 2), dtype=np.float64)
        bucket = int(round(heading / (math.pi / 12.0)))  # 15° 一档
        key = (round(major, 2), round(minor, 2), bucket)
        cached = self._ellipse_cache.get(key)
        if cached is not None:
            return cached

        angle = bucket * (math.pi / 12.0)
        cos_a, sin_a = math.cos(angle), math.sin(angle)
        rings = max(1, int(math.ceil(major / self.point_spacing)))
        chunks = [np.zeros((1, 2), dtype=np.float64)]
        for ring in range(1, rings + 1):
            ratio = ring / rings
            ring_major = major * ratio
            ring_minor = minor * ratio
            perimeter = math.pi * (
                3.0 * (ring_major + ring_minor)
                - math.sqrt((3.0 * ring_major + ring_minor)
                            * (ring_major + 3.0 * ring_minor)))
            count = max(8, int(math.ceil(perimeter / self.point_spacing)))
            phase = np.linspace(0.0, 2.0 * math.pi, count, endpoint=False)
            local_x = ring_major * np.cos(phase)
            local_y = ring_minor * np.sin(phase)
            chunks.append(np.stack(
                [local_x * cos_a - local_y * sin_a,
                 local_x * sin_a + local_y * cos_a], axis=1))
        points = np.concatenate(chunks, axis=0)
        if len(self._ellipse_cache) > 128:
            self._ellipse_cache.clear()
        self._ellipse_cache[key] = points
        return points

    def _footprint_block(self, detection, center_base, stamp_s) -> np.ndarray:
        """按类别铺地面足迹，返回 base_frame 下的点。

        两类目标、两套逻辑：
          - 会动的（person/bicycle，见 ellipse_classes）：半短轴 = 安全包络，
            半长轴 = 包络 + 速度 × 半个时域，中心前移半个时域，
            把「这两帧他会走到哪」也标上，横向只留身位。
            椭圆不是「避障更强」，是「占位更贴合」：固定圆盘横向纵向一样大，
            人正面走来时横向也吃掉 0.5m，窄通道里直接把路堵死。
          - 静态的（椅子/矮箱/桌子）：真实几何已经在 surface points 里
            （相机看到的底座、顶面），这里只铺 margin_static（0.18m）的
            小圆盘补「腿之间 / 被挡住的那块」。用大半径会把虚胖面积带进
            代价地图，窄处堵路。
        速度估不出来（track_id=0 / 刚出现 / 站着不动）时退回圆盘。
        """
        margin = self._footprint_radius(detection)
        center_x = float(center_base[0])
        center_y = float(center_base[1])

        footprint = None
        # 只有白名单内的类才允许椭圆：静态类无论估到什么速度都只铺小圆盘
        # 补洞，几何交给 surface points，不让方向噪声变成一根长条。
        if self.ellipse_enabled and self._ellipse_allowed(detection.class_name):
            velocity = self._velocity_for(detection, center_base, stamp_s)
            if velocity is not None:
                vx, vy = velocity
                speed = math.hypot(vx, vy)
                if speed >= self.ellipse_min_speed:
                    shift = 0.5 * self.ellipse_horizon
                    major = min(margin + speed * shift, self.ellipse_max_major)
                    center_x += vx * shift
                    center_y += vy * shift
                    footprint = self._ellipse_points(
                        major, margin, math.atan2(vy, vx))
        if footprint is None:
            footprint = self._disc_points(margin)
        if footprint.shape[0] == 0:
            return np.zeros((0, 3), dtype=np.float32)

        block = np.empty((footprint.shape[0], 3), dtype=np.float32)
        block[:, 0] = center_x + footprint[:, 0]
        block[:, 1] = center_y + footprint[:, 1]
        block[:, 2] = self.disc_height
        return block

    def _lookup_transform(self, source_frame: str, stamp):
        if not source_frame:
            return None
        if source_frame == self.base_frame:
            return np.eye(4, dtype=np.float64)

        candidates = []
        if stamp.sec or stamp.nanosec:
            candidates.append(Time.from_msg(stamp))
        candidates.append(Time())

        last_error = None
        for target_time in candidates:
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.base_frame, source_frame, target_time,
                    Duration(seconds=self.tf_timeout))
            except TransformException as error:
                last_error = error
                continue
            self._tf_warned = False
            return _matrix_from_transform(transform)

        if not self._tf_warned:
            self._tf_warned = True
            self.get_logger().warn(
                'TF %s -> %s 不可用（%s）。请确认 cerberus_description 已启动'
                '（提供 base_footprint -> camera_link）；单独运行 '
                'semantic_projection.launch.py 会补上这段静态 TF。'
                % (source_frame, self.base_frame, last_error))
        return None

    def _publish(self, stamp, points: np.ndarray, static_points=None):
        """发布代价地图点云；static_points 为 None 时不碰静态话题。"""
        if stamp.sec or stamp.nanosec:
            delayed = Time.from_msg(stamp) - Duration(seconds=self.stamp_delay)
        else:
            delayed = self.get_clock().now() - Duration(seconds=self.stamp_delay)
        delayed_msg = delayed.to_msg()
        self.publisher.publish(
            _make_cloud(self.base_frame, delayed_msg, points))
        if self.static_publisher is not None and static_points is not None:
            self.static_publisher.publish(
                _make_cloud(self.base_frame, delayed_msg, static_points))


def _matrix_from_transform(transform) -> np.ndarray:
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = _quaternion_matrix(
        rotation.x, rotation.y, rotation.z, rotation.w)
    matrix[:3, 3] = [translation.x, translation.y, translation.z]
    return matrix


def _apply(matrix: np.ndarray, points: np.ndarray) -> np.ndarray:
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def _clip(value: float, limit: float) -> float:
    """限幅。速度估计里 ID 串人会瞬间产生几十 m/s 的假值。"""
    return max(-limit, min(limit, float(value)))


def main(args=None):
    rclpy.init(args=args)
    node = SemanticProjectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
