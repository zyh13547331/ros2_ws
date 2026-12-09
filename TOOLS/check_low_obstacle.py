#!/usr/bin/env python3
"""验证低处障碍层是否真的进了局部代价地图。

为什么需要这个：/low_obstacles 有发布、costmap 也订阅了，都不代表
格子真的被标成障碍 —— 高度过滤、范围裁剪、TF 时刻、voxel 都可能
让它静默失效。这个脚本直接读 /local_costmap/costmap 的格子值。

用法（板上）：
    python3 check_low_obstacle.py              # 看一次
    python3 check_low_obstacle.py --watch 30   # 连续看 30 秒
    python3 check_low_obstacle.py --cloud /ultrasonic_points  # 查超声波层

判读：
    在车前方有低矮障碍时，costmap 上对应位置应出现 100（致命）或
    >0 的代价格。脚本会把「有 /low_obstacles 点」与「costmap 上确实
    标了」两件事分开报告，便于定位是哪一环断了。
"""

import argparse
import math
import sys
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2


class Checker(Node):
    def __init__(self, cloud_topic='/low_obstacles'):
        super().__init__('low_obstacle_checker')
        self.cloud = None
        self.costmap = None
        self.cloud_topic = cloud_topic

        # BEST_EFFORT 订阅端可以兼容 RELIABLE 发布端，反过来不行，
        # 所以这里统一用 BEST_EFFORT 最稳。
        sensor_qos = QoSProfile(depth=1)
        sensor_qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self.create_subscription(
            PointCloud2, cloud_topic, self.on_cloud, sensor_qos)

        # costmap 是 transient_local，用 volatile 会一直收不到
        map_qos = QoSProfile(depth=1)
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(
            OccupancyGrid, '/local_costmap/costmap', self.on_costmap, map_qos)

    def on_cloud(self, msg):
        self.cloud = msg

    def on_costmap(self, msg):
        self.costmap = msg

    def report(self):
        if self.costmap is None:
            print('  ✗ 没收到 /local_costmap/costmap')
            return False
        if self.cloud is None:
            print('  ✗ 没收到 %s' % self.cloud_topic)
            return False

        n = self.cloud.width * self.cloud.height
        print('  %-22s%d 点' % (self.cloud_topic, n))
        if n == 0:
            print('  → 当前没有感知到障碍（车前放个纸箱/靠近点再试）')
            return False

        # 点云（base_footprint 系）-> costmap 格子
        info = self.costmap.info
        res = info.resolution
        ox = info.origin.position.x
        oy = info.origin.position.y
        w = info.width
        data = self.costmap.data

        hit = 0
        lethal = 0
        distances = []
        step = self.cloud.point_step
        import struct
        for i in range(n):
            off = i * step
            # PointCloud2 的 x/y/z 在 offset 0/4/8（make_cloud 用紧凑布局）
            x, y, _z = struct.unpack_from('fff', self.cloud.data, off)
            cx = int((x - ox) / res)
            cy = int((y - oy) / res)
            if 0 <= cx < info.width and 0 <= cy < info.height:
                v = data[cy * w + cx]
                if v > 0:
                    hit += 1
                    if v >= 99:
                        lethal += 1
                distances.append((v, math.hypot(x, y)))

        print('  costmap 里被标价        %d/%d 点（%.0f%%）'
              % (hit, n, hit * 100.0 / max(n, 1)))
        print('  其中致命(≥99)           %d' % lethal)
        if distances:
            near = sorted(distances, key=lambda t: t[1])[:5]
            print('  最近几个点（距离 m, 代价）: '
                  + ', '.join('%.2f/%d' % (d, v) for v, d in near))

        ok = hit > 0
        print('  ' + ('✓ 障碍已进入代价地图' if ok
                      else '✗ 点云有数据但 costmap 没标 → 检查高度/范围/TF'))
        return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--watch', type=float, default=0,
                    help='连续观察多少秒（默认只看一次）')
    ap.add_argument('--cloud', default='/low_obstacles',
                    help='要检查的点云话题，如 /ultrasonic_points')
    args = ap.parse_args()

    rclpy.init()
    node = Checker(args.cloud)
    t0 = time.time()
    last = 0.0
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
        elapsed = time.time() - t0
        if args.watch <= 0:
            if node.cloud is not None and node.costmap is not None:
                break
            if elapsed > 10:
                break
        elif elapsed - last >= 5.0:
            last = elapsed
            print('[%5.1fs]' % elapsed)
            node.report()
        if args.watch > 0 and elapsed >= args.watch:
            break
    if args.watch <= 0:
        print('[一次性检查]')
        node.report()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())