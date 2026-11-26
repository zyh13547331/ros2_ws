#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""C++/Python 语义投影数值对齐校验。

同一组合成输入（camera_info + 16UC1 深度图 + 检测框）喂给两个节点：
  - C++：src/semantic_projection_node.cpp，输出 /sem_cpp
  - Python：scripts/_archive/semantic_projection_node.py，输出 /sem_py
然后按 (x,y,z) 排序逐点比距离，统计最大偏差与点数差。

用法（车上，先起 static TF 与两个节点，再跑本脚本）：
  python3 /tmp/sem_compare.py
"""
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header

from cerberus_msgs.msg import Detection, DetectionArray

W, H = 640, 480
FX, FY, CX, CY = 550.0, 550.0, 320.0, 240.0


def make_depth():
    """造一张 16UC1 深度图：三个矩形区域分别是 1.2m/2.0m/0.8m 的'物体'，
    背景 4m，外加一条 0 值（无回波）带用来触发单目兜底分支。"""
    img = np.full((H, W), 4000, dtype=np.uint16)
    img[100:200, 100:220] = 1200      # 框1：person
    img[220:300, 300:420] = 2000      # 框2：chair（静态类）
    img[150:260, 450:540] = 800       # 框3：bicycle
    img[0:40, :] = 0                  # 无回波带
    img[250:320, 40:120] = 0          # 全零框：触发单目兜底
    return img


BOXES = [
    ('person', 100, 220, 100, 200, 0.9, 7),
    ('chair', 300, 420, 220, 300, 0.8, 3),
    ('bicycle', 450, 540, 150, 260, 0.4, 11),   # 低置信度
    ('tvmonitor', 40, 120, 250, 320, 0.9, 0),   # 框内全 0 -> 单目兜底
    ('cup', 250, 260, 100, 104, 0.9, 0),        # 点太少 -> 应被丢弃
]


class Harness(Node):
    def __init__(self):
        super().__init__('sem_compare')
        self.qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        # 输入走 /t/* 独立话题，不碰真实栈的 /camera/*、/cerberus/*
        self.info_pub = self.create_publisher(CameraInfo, '/t/camera_info', 10)
        self.depth_pub = self.create_publisher(Image, '/t/depth', 10)
        self.det_pub = self.create_publisher(DetectionArray, '/t/detections', 10)
        self.track_pub = self.create_publisher(DetectionArray, '/t/tracks', 10)
        self.cpp = {}
        self.py = {}
        self.cpp_static = {}
        self.py_static = {}
        for topic, store in (('/sem_cpp', self.cpp), ('/sem_py', self.py),
                             ('/sem_cpp_static', self.cpp_static),
                             ('/sem_py_static', self.py_static)):
            self.create_subscription(
                PointCloud2, topic, lambda m, s=store: self._cb(m, s), self.qos)

    def _cb(self, msg, store):
        store['msg'] = msg

    def spin_once(self, sec=0.2):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def publish_inputs(self, stamp, frame):
        info = CameraInfo()
        info.header = Header(stamp=stamp, frame_id='camera_color_optical_frame')
        info.width, info.height = W, H
        info.k = [FX, 0.0, CX, 0.0, FY, CY, 0.0, 0.0, 1.0]
        self.info_pub.publish(info)

        img = make_depth()
        depth = Image()
        depth.header = Header(stamp=stamp, frame_id='camera_link')
        depth.height, depth.width = H, W
        depth.encoding = '16UC1'
        depth.is_bigendian = 0
        depth.step = W * 2
        depth.data = img.tobytes()
        self.depth_pub.publish(depth)

        dets = DetectionArray()
        dets.header = Header(stamp=stamp, frame_id='camera_color_optical_frame')
        for name, x0, x1, y0, y1, conf, tid in BOXES:
            # person 每帧左移 12px：让 track 中心产生位移，驱动测速+椭圆分支
            if name == 'person':
                x0 += 12 * frame
                x1 += 12 * frame
            d = Detection()
            d.class_name = name
            d.confidence = conf
            d.x_min, d.x_max = float(x0), float(x1)
            d.y_min, d.y_max = float(y0), float(y1)
            d.track_id = tid
            dets.detections.append(d)
        self.det_pub.publish(dets)
        # 跟踪话题同帧同内容（带 track_id），驱动椭圆/track_min_hits 分支
        tracks = DetectionArray()
        tracks.header = dets.header
        tracks.detections = list(dets.detections)
        self.track_pub.publish(tracks)


def to_points(msg):
    if msg is None:
        return np.zeros((0, 3), dtype=np.float32)
    n = msg.width * msg.height
    if n == 0:
        return np.zeros((0, 3), dtype=np.float32)
    arr = np.frombuffer(msg.data, dtype=np.float32).reshape(n, 3)
    return arr


def compare(a, b, label):
    print(f'--- {label}: cpp={len(a)} py={len(b)}')
    if len(a) != len(b):
        print(f'  !! 点数不一致：{len(a)} vs {len(b)}')
        if min(len(a), len(b)) == 0:
            return False
    n = min(len(a), len(b))
    if n == 0:
        # 两边都空（或点数不同但其中一边为 0）：无点可比，按点数是否一致判定
        return len(a) == len(b)
    aa = a[np.lexsort((a[:, 1], a[:, 0], a[:, 2]))][:n]
    bb = b[np.lexsort((b[:, 1], b[:, 0], b[:, 2]))][:n]
    diff = np.linalg.norm(aa.astype(np.float64) - bb.astype(np.float64), axis=1)
    print(f'  最大逐点偏差 {diff.max():.6f} m，平均 {diff.mean():.6f} m')
    return bool(diff.max() < 1e-4)


def main():
    rclpy.init()
    node = Harness()
    ok_all = True
    # 多帧：让 track_min_hits=3 生效，并让速度估计产生非零速度（中心略移）
    for frame in range(6):
        stamp = node.get_clock().now().to_msg()
        node.publish_inputs(stamp, frame)
        node.spin_once(0.6)
        print(f'== frame {frame} ==')
        ok = compare(to_points(node.cpp.get('msg')), to_points(node.py.get('msg')), 'main')
        ok = compare(to_points(node.cpp_static.get('msg')),
                     to_points(node.py_static.get('msg')), 'static') and ok
        ok_all = ok_all and ok
    print('RESULT:', 'MATCH' if ok_all else 'MISMATCH')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok_all else 1


if __name__ == '__main__':
    sys.exit(main())
