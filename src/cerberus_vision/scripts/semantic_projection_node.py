#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""语义障碍投影节点：把 YOLO 检测框 + 深度点云合成 3D 障碍点云。

职责边界（只做一件事）：
  - 不做检测（cerberus_vision/vision_node 做）
  - 不做跟踪（后续 ByteTrack）
  - 不做避障决策（Nav2 做）
  - 不直接发 /cmd_vel（底盘做）

链路：
  /camera/color/image_raw       -> vision_node        -> /cerberus/detections
  /camera/depth/points          -> 本节点  }          -> /semantic_obstacles
  /camera/color/camera_info     -> 本节点  }

算法：
  1. 点云逐点投影回图像平面（用 camera_info 的 fx/fy/cx/cy），落在检测框内的点
     就是该目标的深度采样。
  2. 取近端分位数（默认 15%）作为目标表面距离，只保留该距离 + depth_band 以内的
     点，把框里带进来的背景（墙、柜子）剔掉。
  3. 表面点转到 base_frame，按高度裁掉地面和天花板，作为真实几何发布。
  4. 再按类别在目标 xy 处铺一片半径 margin 的地面圆盘，补上「相机看不到的部分」
     （椅子底座、人腿之间的空档）。这才是解决 19cm 激光平面看不见低处障碍的关键。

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

        # 按类别膨胀半径。person 1.0 / bicycle|car 0.7 / 其他 0.5。
        self.margin_person = float(self.declare_parameter('margin_person', 1.0).value)
        self.margin_bicycle = float(
            self.declare_parameter('margin_bicycle', 0.7).value)
        self.margin_car = float(self.declare_parameter('margin_car', 0.7).value)
        self.margin_default = float(
            self.declare_parameter('margin_default', 0.5).value)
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

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            CameraInfo, self.camera_info_topic, self._on_camera_info,
            QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE))
        self.create_subscription(
            DetectionArray, self.detections_topic, self._on_detections, 10)
        if self.depth_source == 'image':
            self.create_subscription(
                Image, self.depth_topic, self._on_depth, _points_qos())
        else:
            self.create_subscription(
                PointCloud2, self.pointcloud_topic, self._on_cloud,
                _points_qos())

        self.publisher = self.create_publisher(PointCloud2, self.output_topic, 10)
        self.create_timer(1.0 / self.process_rate, self._process)

        source = (f'image={self.depth_topic}'
                  if self.depth_source == 'image'
                  else f'cloud={self.pointcloud_topic}')
        self.get_logger().info(
            'semantic projection started: detections=%s %s info=%s -> %s '
            '(base_frame=%s)'
            % (self.detections_topic, source,
               self.camera_info_topic, self.output_topic, self.base_frame))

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

        blocks = []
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
            margin = self._margin_for(detection.class_name)

            if self.disc_enabled:
                disc = self._disc_points(margin)
                if disc.shape[0] > 0:
                    block = np.empty((disc.shape[0], 3), dtype=np.float32)
                    block[:, 0] = center_base[0] + disc[:, 0]
                    block[:, 1] = center_base[1] + disc[:, 1]
                    block[:, 2] = self.disc_height
                    blocks.append(block)

            if self.publish_surface_points:
                surface = _apply(transform, selected.astype(np.float64))
                keep = (
                    (surface[:, 2] >= self.surface_min_height) &
                    (surface[:, 2] <= self.surface_max_height)
                )
                surface = surface[keep]
                if surface.shape[0] > 0:
                    blocks.append(surface[::self.surface_stride].astype(np.float32))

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

        self._publish(cloud.header.stamp, points)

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

        detections = self._fresh_detections()
        if not detections:
            # 没检测到东西也要发空云，否则代价地图上会残留上一次的标记
            self._publish(stamp, np.zeros((0, 3), dtype=np.float32))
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
            if int(valid.sum()) < self.min_points:
                summaries.append('%s@no-depth' % detection.class_name)
                continue
            vs, us = np.nonzero(valid)
            z = roi[valid].astype(np.float32) * np.float32(self.depth_units)
            x = ((us.astype(np.float32) + u0 - np.float32(cx))
                 * z / np.float32(fx))
            y = ((vs.astype(np.float32) + v0 - np.float32(cy))
                 * z / np.float32(fy))
            selected = np.stack([x, y, z], axis=1)

            # 只留近端那一层，去掉框里带进来的背景（判据与点云路线一致）
            near = float(np.percentile(selected[:, 2], self.near_percentile))
            selected = selected[selected[:, 2] <= near + self.depth_band]
            if selected.shape[0] < self.min_points:
                summaries.append('%s@bg-only' % detection.class_name)
                continue

            center_cam = np.median(selected, axis=0).astype(np.float64)
            distance = float(np.linalg.norm(center_cam))
            if transform is None:
                summaries.append(
                    '%s@%.2fm(no-tf)' % (detection.class_name, distance))
                continue

            center_base = _apply(transform, center_cam.reshape(1, 3))[0]
            margin = self._margin_for(detection.class_name)

            if self.disc_enabled:
                disc = self._disc_points(margin)
                if disc.shape[0] > 0:
                    block = np.empty((disc.shape[0], 3), dtype=np.float32)
                    block[:, 0] = center_base[0] + disc[:, 0]
                    block[:, 1] = center_base[1] + disc[:, 1]
                    block[:, 2] = self.disc_height
                    blocks.append(block)

            if self.publish_surface_points:
                surface = _apply(transform, selected.astype(np.float64))
                keep = (
                    (surface[:, 2] >= self.surface_min_height) &
                    (surface[:, 2] <= self.surface_max_height)
                )
                surface = surface[keep]
                if surface.shape[0] > 0:
                    blocks.append(
                        surface[::self.surface_stride].astype(np.float32))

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
                'semantic: %s -> %d pts'
                % (' | '.join(summaries), points.shape[0]),
                throttle_duration_sec=1.0)
        elif points.shape[0] == 0 and not self._empty_warned:
            self._empty_warned = True
            self.get_logger().info(
                'semantic: 检测框内没有足够的有效深度点（目标太近/太远），'
                '本次不发障碍')

        self._publish(stamp, points)

    # ------------------------------------------------------------------ 工具

    def _fresh_detections(self):
        message = self._detections
        if message is None or not message.detections:
            return []
        stamp = message.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            return list(message.detections)
        age = (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds * 1e-9
        if age > self.detection_timeout:
            return []
        return list(message.detections)

    def _margin_for(self, class_name: str) -> float:
        if class_name == 'person':
            return self.margin_person
        if class_name == 'bicycle':
            return self.margin_bicycle
        if class_name in ('car', 'motorbike', 'bus', 'truck'):
            return self.margin_car
        return self.margin_default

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

    def _publish(self, stamp, points: np.ndarray):
        if stamp.sec or stamp.nanosec:
            delayed = Time.from_msg(stamp) - Duration(seconds=self.stamp_delay)
        else:
            delayed = self.get_clock().now() - Duration(seconds=self.stamp_delay)
        self.publisher.publish(_make_cloud(self.base_frame, delayed.to_msg(), points))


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
