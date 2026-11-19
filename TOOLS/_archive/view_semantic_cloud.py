#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 /semantic_obstacles 点云在终端里画成俯视图（无 GUI 也能看形状）。

用法：
  python3 TOOLS/view_semantic_cloud.py              # 连打 3 帧后退出
  python3 TOOLS/view_semantic_cloud.py --frames 10  # 打 10 帧
  python3 TOOLS/view_semantic_cloud.py --watch      # 持续刷新，Ctrl-C 退出

为什么需要它：板子没有显示器，RViz 跑不起来；而判断「椭圆对不对」
「静态类是不是小圆盘」只看点数看不出形状。这里把点云按 5cm 栅格投影成
字符画，并顺带算出 xy 平面的主轴（PCA）：

  长短轴比 ≈ 1.0  -> 圆盘（静止的人 / 静态物体）
  长短轴比 > 1.5  -> 椭圆（有人在走，长轴应指向运动方向）
  方向角 0° = 沿车头方向(前)，+90° = 朝左

需要先 source ROS 环境：
  source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
"""

import argparse
import math

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2

RAMP = ' .:-=+*#%@'
X_RANGE = (0.0, 2.5)      # 车前方向范围（m）
Y_RANGE = (-1.2, 1.2)     # 左右范围（m）
CELL = 0.10               # 栅格边长（m）。0.05 更细但终端里看不清，0.10 够判形状


def _parse_xyz(message: PointCloud2):
    offsets = {field.name: field.offset for field in message.fields}
    if 'x' not in offsets or 'y' not in offsets:
        return None
    total = message.width * message.height
    if total == 0 or not message.data:
        return np.zeros((0, 3), dtype=np.float32)
    dtype = np.dtype({
        'names': ['x', 'y', 'z'],
        'formats': [np.float32, np.float32, np.float32],
        'offsets': [offsets['x'], offsets['y'], offsets.get('z', 8)],
        'itemsize': message.point_step,
    })
    rows = np.ndarray(shape=(total,), dtype=dtype,
                      buffer=memoryview(message.data))
    points = np.stack([rows['x'], rows['y'], rows['z']], axis=1)
    return points[np.isfinite(points).all(axis=1)]


def _render(points: np.ndarray) -> str:
    columns = int(round((Y_RANGE[1] - Y_RANGE[0]) / CELL))
    rows = int(round((X_RANGE[1] - X_RANGE[0]) / CELL))
    grid = np.zeros((rows, columns), dtype=np.int32)

    inside = (
        (points[:, 0] >= X_RANGE[0]) & (points[:, 0] < X_RANGE[1]) &
        (points[:, 1] >= Y_RANGE[0]) & (points[:, 1] < Y_RANGE[1])
    )
    selected = points[inside]
    if selected.shape[0]:
        row_index = ((selected[:, 0] - X_RANGE[0]) / CELL).astype(np.int32)
        col_index = ((selected[:, 1] - Y_RANGE[0]) / CELL).astype(np.int32)
        np.add.at(grid, (row_index, col_index), 1)

    peak = grid.max() if grid.size else 0
    lines = []
    lines.append('   y=%.1fm' % Y_RANGE[0]
                 + ' ' * max(0, columns - 12) + 'y=+%.1fm' % Y_RANGE[1])
    for row in range(rows - 1, -1, -1):   # 远处在上
        text = []
        for col in range(columns):
            count = grid[row, col]
            if count == 0:
                text.append(' ')
            else:
                level = 1 + int((len(RAMP) - 2) * min(1.0, count / max(peak, 1)))
                text.append(RAMP[min(level, len(RAMP) - 1)])
        marker = '<' if row == 0 else ' '
        lines.append('%4.2fm|%s%s' % (X_RANGE[0] + row * CELL,
                                      ''.join(text), marker))
    lines.append('      ' + '-' * columns + '  ^ 车头朝上')
    return '\n'.join(lines)


def _describe(points: np.ndarray) -> str:
    inside = points[
        (points[:, 0] >= X_RANGE[0]) & (points[:, 0] < X_RANGE[1]) &
        (points[:, 1] >= Y_RANGE[0]) & (points[:, 1] < Y_RANGE[1])]
    if inside.shape[0] < 3:
        return '点数不足，无形状信息'
    xy = inside[:, :2].astype(np.float64)
    center = xy.mean(axis=0)
    cov = np.cov((xy - center).T)
    values, vectors = np.linalg.eigh(cov)
    order = np.argsort(values)[::-1]
    values = values[order]
    vectors = vectors[:, order]
    major = 2.0 * math.sqrt(max(values[0], 1e-9))   # 2σ 近似半轴
    minor = 2.0 * math.sqrt(max(values[1], 1e-9))
    heading = math.degrees(math.atan2(vectors[1, 0], vectors[0, 0]))
    return ('中心 xy=(%.2f, %.2f)  x范围 %.2f~%.2f  y范围 %.2f~%.2f  '
            '半轴 %.2f/%.2f 长短轴比 %.2f 方向 %.0f°'
            % (center[0], center[1], inside[:, 0].min(), inside[:, 0].max(),
               inside[:, 1].min(), inside[:, 1].max(),
               major, minor, major / max(minor, 1e-6), heading))


class Viewer(Node):
    def __init__(self, frames: int, watch: bool):
        super().__init__('semantic_cloud_viewer')
        self.remaining = frames
        self.watch = watch
        self.count = 0
        self.create_subscription(
            PointCloud2, '/semantic_obstacles', self._on_cloud, 10)

    def _on_cloud(self, message: PointCloud2):
        points = _parse_xyz(message)
        if points is None:
            self.get_logger().error('点云缺少 x/y 字段')
            return
        self.count += 1
        if self.watch:
            print('\033[H\033[2J', end='')
        print('==== 第 %d 帧  frame_id=%s  点数=%d'
              % (self.count, message.header.frame_id, points.shape[0]))
        if points.shape[0]:
            print(_describe(points))
        print(_render(points))
        if not self.watch:
            self.remaining -= 1
            if self.remaining <= 0:
                raise SystemExit(0)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--frames', type=int, default=3)
    parser.add_argument('--watch', action='store_true')
    args = parser.parse_args()

    rclpy.init()
    node = Viewer(args.frames, args.watch)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
