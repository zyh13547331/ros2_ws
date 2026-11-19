#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""相机外参自检：用深度图拟合地面，反推离地高度与俯仰角。

为什么需要
----------
`cerberus_vision` 的语义投影和 `follow_person` 的单目兜底测距都默认
「相机离地 0.15m、光轴水平」。这两个值目前硬编码在 launch/URDF 里，
装歪了没有任何报错，只会表现为「障碍物比实际近/远」「人站着却测出 1.4m」。

本工具不要求标定板：把车放在平整地面、相机视野下半部分能看到地面即可。
它在一次深度帧里取下半区有效点，拟合地面平面，输出实测的离地高度和
俯仰角，并给出建议填入 launch 的数值。

用法
----
    python3 TOOLS/check_extrinsics.py
    python3 TOOLS/check_extrinsics.py --camera-height 0.135 --samples 12

前提：相机已启动，`/camera/color/camera_info` 与 `/camera/depth/image_raw`
有数据（bringup 或 depth_semantic.launch.py 均可）。
"""

import argparse
import math
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import CameraInfo, Image


def _depth_array(message: Image):
    """把 Image 转成以米为单位的 float32 数组；不支持时返回 None。"""
    itemsize = {'16UC1': 2, 'mono16': 2, '32FC1': 4}.get(message.encoding)
    if itemsize is None:
        return None
    if message.step != message.width * itemsize:
        return None
    if message.encoding == '32FC1':
        depth = np.frombuffer(message.data, dtype=np.float32)
    else:
        depth = np.frombuffer(message.data, dtype=np.uint16).astype(np.float32)
        depth *= 0.001
    return depth.reshape(message.height, message.width)


class ExtrinsicsProbe(Node):
    def __init__(self):
        super().__init__('extrinsics_probe')
        depth_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                               reliability=ReliabilityPolicy.BEST_EFFORT)
        self.info = None
        self.depth = None
        self.create_subscription(
            CameraInfo, '/camera/color/camera_info', self._on_info, 10)
        self.create_subscription(
            Image, '/camera/depth/image_raw', self._on_depth, depth_qos)

    def _on_info(self, msg):
        self.info = msg

    def _on_depth(self, msg):
        array = _depth_array(msg)
        if array is not None:
            self.depth = array


def _fit_plane(points):
    """最小二乘平面拟合，返回 (法向量, 到原点距离, 内点率)。"""
    centroid = points.mean(axis=0)
    centered = points - centroid
    # 最小奇异向量 = 平面法向
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    normal = vh[-1]
    normal /= np.linalg.norm(normal)
    distance = float(normal @ centroid)
    residuals = np.abs(centered @ normal)
    scale = np.median(residuals) + 1e-6
    inliers = residuals < max(0.02, 3.0 * scale)
    return normal, distance, float(inliers.mean())


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='用深度图检查相机离地高度与俯仰角')
    parser.add_argument('--camera-height', type=float, default=0.135,
                        help='launch/URDF 里当前配置的相机高度（m）')
    parser.add_argument('--samples', type=int, default=6,
                        help='用于拟合的深度帧数（取平均，抗单帧噪声）')
    parser.add_argument('--timeout', type=float, default=10.0,
                        help='等待首帧的超时（s）')
    args = parser.parse_args(argv)

    rclpy.init()
    node = ExtrinsicsProbe()
    heights = []
    pitches = []
    inlier_rates = []
    used = 0
    try:
        while used < max(1, args.samples):
            rclpy.spin_once(node, timeout_sec=args.timeout)
            if node.info is None or node.depth is None:
                print('等待 camera_info / depth 超时；先确认相机已启动',
                      file=sys.stderr)
                return 1
            k = node.info.k
            fx, fy, cx, cy = k[0], k[4], k[2], k[5]
            if fx <= 0.0 or fy <= 0.0:
                continue
            depth = node.depth
            node.depth = None
            h, w = depth.shape
            stride = 4
            v0 = int(min(h - 1, max(cy + 8.0, 0.0)))
            if v0 >= h - 1:
                print('图像下半部分不可用，检查相机安装角度', file=sys.stderr)
                return 1
            rows, cols = np.mgrid[v0:h:stride, 0:w:stride]
            z = depth[v0:h:stride, 0:w:stride]
            valid = (z >= 0.6) & (z <= 3.0)
            if int(valid.sum()) < 200:
                continue
            x = (cols - cx) * z / fx
            y = (rows - cy) * z / fy
            points = np.stack([x[valid], y[valid], z[valid]], axis=1)
            # 只取光学中心以下（y>0）的点，避免把墙面/家具当地面
            points = points[points[:, 1] > 0.02]
            if len(points) < 200:
                continue
            normal, distance, rate = _fit_plane(points.astype(np.float64))
            if normal[1] > 0.0:          # 统一成 y 朝下（地面在相机下方）
                normal, distance = -normal, -distance
            heights.append(abs(distance))
            # 水平安装时地面法向在相机系里应为 (0,-1,0)；
            # 与它的夹角就是俯仰偏差（正值 = 光轴朝下）。
            flat = np.array([0.0, -1.0, 0.0])
            pitch = math.degrees(math.acos(
                float(np.clip(normal @ flat, -1.0, 1.0))))
            if normal[2] < 0.0:
                pitch = -pitch
            pitches.append(pitch)
            inlier_rates.append(rate)
            used += 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    height = float(np.mean(heights))
    pitch = float(np.mean(pitches))
    rate = float(np.mean(inlier_rates))
    print(f'拟合帧数     : {used}（内点率均值 {rate * 100:.0f}%）')
    print(f'实测离地高度 : {height:.3f} m（配置 {args.camera_height:.3f} m，'
          f'偏差 {height - args.camera_height:+.3f} m）')
    print(f'实测俯仰角   : {pitch:+.2f}°（正 = 光轴朝下）')
    print()
    print('建议：')
    print(f'  depth_semantic.launch.py camera_z:={height:.3f} '
          f'camera_pitch:={math.radians(pitch):.4f}')
    print(f'  task_params.yaml camera_height: {height:.3f}')
    if abs(height - args.camera_height) > 0.02 or abs(pitch) > 3.0:
        print('  偏差偏大：深度投影的距离会有同量级误差，先修正再调语义参数。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
