#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""全局语义接入验收：椅子到底有没有进全局代价地图，搬走后会不会留鬼影。

为什么不能靠 RViz 看一眼
------------------------
"路径绕开了"是个主观判断：可能是绕开了椅子，也可能是绕开了膨胀层、绕开了
地图边界的未知区，甚至只是 NavFn 的代价惩罚在起作用。所以这里做两件客观检查：

  1. marking：静态语义点（/semantic_obstacles_static）投影到 map 系后，
     对应的全局代价地图格子必须是高代价（>= 50）。低于这个比例就是没接上。
  2. clearing：曾经因为静态语义被标高的格子，在静态目标消失 3s 之后，
     必须回落到自由（< 50）。不回落 = 全局图留鬼影，椅子搬走后会永久绕路。

用法（先起 bringup，椅子放进视野，再跑）
-----------------------------------------
  python3 TOOLS/check_global_semantic.py              # 20s 观察
  python3 TOOLS/check_global_semantic.py --duration 30 --min-coverage 0.8

把椅子拿走的窗口内保持运行，它会自动做第 2 项检查并打印结论。
退出码：0 全部通过，1 有失败项（可直接塞进 CI/脚本）。
"""

import argparse
import math
import sys

import rclpy
from cerberus_msgs.msg import DetectionArray
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

CLOUD_TOPIC = '/semantic_obstacles_static'
DETECTIONS_TOPIC = '/cerberus/detections'
COSTMAP_TOPIC = '/global_costmap/costmap'
MAP_FRAME = 'map'
HIGH_COST = 50          # 代价地图里 50 以上算"规划器会躲"
GHOST_WAIT = 3.0        # s，目标消失后等多久再判鬼影


class Checker(Node):

    def __init__(self, duration, min_coverage):
        super().__init__('check_global_semantic')
        self.duration = duration
        self.min_coverage = min_coverage
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PointCloud2, CLOUD_TOPIC, self._on_cloud, qos)
        self.create_subscription(OccupancyGrid, COSTMAP_TOPIC,
                                 self._on_costmap, qos)
        self.create_subscription(DetectionArray, DETECTIONS_TOPIC,
                                 self._on_detections, 10)

        self.cloud = None
        self.cloud_at = None
        self.costmap = None
        self.cells = {}             # (mx,my) -> 最近一次判定为"语义标记"的时刻
        self.coverage = []          # 每次检查的覆盖率
        self.stale_fail = 0
        self.start = self.get_clock().now()
        self.done = False
        # ---- 诊断计数：只有这样才能分开"没数据 / 空点云 / TF 坏" ----
        self.cloud_msgs = 0
        self.cloud_nonempty = 0
        self.costmap_msgs = 0
        self.tf_error = ''
        self.costmap_frame = ''
        self.detection_counts = {}   # class_name -> 次数

    # ---- 回调 ----
    def _on_cloud(self, msg):
        self.cloud = msg
        self.cloud_at = self.get_clock().now()
        self.cloud_msgs += 1
        if int(msg.width) > 0:
            self.cloud_nonempty += 1

    def _on_costmap(self, msg):
        self.costmap = msg
        self.costmap_frame = msg.header.frame_id
        self.costmap_msgs += 1
        self.check()

    def _on_detections(self, msg):
        for det in msg.detections:
            name = str(det.class_name)
            self.detection_counts[name] = self.detection_counts.get(name, 0) + 1

    # ---- 检查 ----
    def check(self):
        if self.costmap is None or self.done:
            return
        now = self.get_clock().now()
        if (now - self.start).nanoseconds * 1e-9 > self.duration:
            self.done = True
            return

        points = self._static_points_map()
        if points is None:
            return

        if not points:
            self._check_ghost(now)
            return

        hits = 0
        for x, y in points:
            index = self._index(x, y)
            if index is None:
                continue
            if self.costmap.data[index] >= HIGH_COST:
                hits += 1
                self.cells[(int(round(x / self.costmap.info.resolution)),
                            int(round(y / self.costmap.info.resolution)))] = now
        total = len(points)
        if total:
            self.coverage.append(hits / total)

    def _check_ghost(self, now):
        """静态目标已经不在视野里：之前标高的格子该回落了。"""
        if not self.cells:
            return
        gone = (now - self.cloud_at).nanoseconds * 1e-9 if self.cloud_at else 0.0
        if gone < GHOST_WAIT:
            return
        res = self.costmap.info.resolution
        for (mx, my), seen in list(self.cells.items()):
            if (now - seen).nanoseconds * 1e-9 < GHOST_WAIT:
                continue
            x = (mx + 0.5) * res
            y = (my + 0.5) * res
            index = self._index(x, y)
            if index is None:
                continue
            if self.costmap.data[index] >= HIGH_COST:
                self.stale_fail += 1
                # 只报一次，避免同一个格子每次更新都加
                del self.cells[(mx, my)]

    # ---- 工具 ----
    def _static_points_map(self):
        """静态语义点 -> map 系下的 (x,y) 采样列表。"""
        if self.cloud is None:
            return None
        frame = self.cloud.header.frame_id
        try:
            tf = self.tf_buffer.lookup_transform(
                MAP_FRAME, frame, Time(), Duration(seconds=0.2))
        except TransformException as exc:
            self.tf_error = f'{MAP_FRAME} -> {frame}: {exc}'
            return None
        self.tf_error = ''
        points = point_cloud2.read_points_numpy(
            self.cloud, field_names=('x', 'y', 'z'), skip_nans=True)
        if points.size == 0:
            return []
        # 只取地面附近，和全局参数 max_obstacle_height 对齐
        keep = points[(points[:, 2] >= 0.0) & (points[:, 2] <= 1.2)]
        if keep.size == 0:
            return []
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        sampled = keep[::max(1, len(keep) // 200)]
        return [(t.x + cos_y * p[0] - sin_y * p[1],
                 t.y + sin_y * p[0] + cos_y * p[1]) for p in sampled]

    def _index(self, x, y):
        info = self.costmap.info
        mx = int((x - info.origin.position.x) / info.resolution)
        my = int((y - info.origin.position.y) / info.resolution)
        if 0 <= mx < info.width and 0 <= my < info.height:
            return my * info.width + mx
        return None

    # ---- 结论 ----
    def report(self):
        # 先按「数据到了哪一步」逐层判，否则同一个 FAIL 会导致查错方向：
        # 空点云和 TF 坏都是「没覆盖率」，但修法完全不同。
        if self.cloud_msgs == 0:
            print(f'[FAIL] 没收到任何 {CLOUD_TOPIC}。'
                  '先确认 semantic_projection 在跑：'
                  'ros2 topic hz ' + CLOUD_TOPIC)
            return 1
        if self.cloud_nonempty == 0:
            print(f'[FAIL] {CLOUD_TOPIC} 收到 {self.cloud_msgs} 帧，'
                  '全部是空点云（width=0）：没有任何静态类别被投出来。')
            if self.detection_counts:
                print('  检测到的类别：' + '，'.join(
                    f'{k}x{v}' for k, v in
                    sorted(self.detection_counts.items(),
                           key=lambda kv: -kv[1])))
            else:
                print('  /cerberus/detections 也没有数据：视觉节点没跑或没检测结果。')
            print('  检查：ros2 param get /semantic_projection static_classes '
                  '（类别名要和 COCO 的 class_name 一致）；'
                  '检测白名单是否包含 chair：ros2 param get /vision_node enable_classes')
            return 1
        if self.costmap_msgs == 0:
            print(f'[FAIL] 没收到 {COSTMAP_TOPIC}。Nav2 起了吗？'
                  '（ros2 topic hz ' + COSTMAP_TOPIC + '）')
            return 1
        if not self.coverage:
            print('[FAIL] 有静态点云、也有代价地图，但算不出覆盖率。')
            if self.tf_error:
                print(f'  TF 失败：{self.tf_error}')
                print('  检查：ros2 run tf2_ros tf2_echo map base_footprint')
            else:
                print(f'  代价地图 frame={self.costmap_frame!r}，'
                      f'期望 {MAP_FRAME!r}（localization:=none 时用的是 odom 系）。')
                print('  或静态点在 map 视野外（地图未覆盖处）。')
            return 1

        ok = True
        mean_cov = sum(self.coverage) / len(self.coverage)
        worst = min(self.coverage)
        print(f'[marking] 采样帧 {len(self.coverage)}，'
              f'平均覆盖率 {mean_cov:.1%}，最差 {worst:.1%}')
        if mean_cov < self.min_coverage:
            print(f'[FAIL] 覆盖率低于 {self.min_coverage:.0%}：'
                  '检查全局 obstacle_layer 的 semantic_static 源、'
                  'obstacle_max_range（照抄局部的 1.5 会丢掉远处椅子）')
            ok = False
        else:
            print('[ OK ] 静态语义已进入全局代价地图')

        if self.stale_fail:
            print(f'[FAIL] {self.stale_fail} 个格子目标消失后仍是高代价：'
                  '全局图留鬼影，椅子搬走后会永久绕路')
            ok = False
        else:
            print('[ OK ] 目标消失后未见鬼影（或本次没触发清空窗口）')
        return 0 if ok else 1


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--duration', type=float, default=20.0)
    parser.add_argument('--min-coverage', type=float, default=0.8)
    args = parser.parse_args()

    rclpy.init()
    node = Checker(args.duration, args.min_coverage)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
            if (node.get_clock().now() - node.start).nanoseconds * 1e-9 \
                    > args.duration:
                break
        sys.exit(node.report())
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
