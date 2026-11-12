#!/usr/bin/env python3
"""读一条话题消息并打印全文。

为什么需要它：板子上 `ros2 topic echo --once` 经常报
"rcl node's context is invalid" 或者直接空返回（负载高时 CLI 起不来），
用自己写的 rclpy 订阅更稳。

# 用法:
#   python3 TOOLS/topic_once.py /battery_state
#   python3 TOOLS/topic_once.py /diagnostics --timeout 8
#   python3 TOOLS/topic_once.py /cerberus/detections --rate 5     # 只测频率
"""
import argparse
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy,
)
from rosidl_runtime_py.utilities import get_message


class Once(Node):
    def __init__(self, topic, type_name):
        super().__init__('topic_once')
        cls = get_message(type_name)
        self.msg = None
        self.count = 0
        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST, depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.sub = self.create_subscription(cls, topic, self._cb, qos)

    def _cb(self, msg):
        self.msg = msg
        self.count += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('topic')
    ap.add_argument('--timeout', type=float, default=6.0)
    ap.add_argument('--rate', type=float, default=0.0,
                    help='>0 时改为在这么多个秒内统计频率，不打印消息内容')
    args = ap.parse_args()

    rclpy.init()
    probe = Node('topic_type_probe')
    types = dict(probe.get_topic_names_and_types())
    probe.destroy_node()
    if args.topic not in types:
        print(f'[FAIL] 话题不存在：{args.topic}')
        print('现有话题：')
        for name in sorted(types):
            print('  ' + name)
        rclpy.shutdown()
        sys.exit(1)

    type_name = types[args.topic][0]
    node = Once(args.topic, type_name)
    import time

    if args.rate > 0.0:
        t0 = time.time()
        while time.time() - t0 < args.rate:
            rclpy.spin_once(node, timeout_sec=0.1)
        span = time.time() - t0
        print(f'{args.topic}: {node.count} 帧 / {span:.1f}s = '
              f'{node.count / span:.2f} Hz')
        node.destroy_node()
        rclpy.shutdown()
        return

    end = time.time() + args.timeout
    while time.time() < end and node.msg is None:
        rclpy.spin_once(node, timeout_sec=0.1)

    if node.msg is None:
        print(f'[FAIL] {args.timeout:.0f}s 内没收到 {args.topic}（类型 {type_name}）')
    else:
        print(f'== {args.topic} ({type_name}) ==')
        dets = getattr(node.msg, 'detections', None)
        if dets is not None:
            # DetectionArray 打紧凑摘要，否则几十条消息会把屏幕刷掉
            for d in dets:
                print(f'  {d.class_name:<14} conf={d.confidence:.2f} '
                      f'track={d.track_id} '
                      f'box=({d.x_min:.0f},{d.y_min:.0f})-({d.x_max:.0f},{d.y_max:.0f})')
            if not dets:
                print('  (空)')
        else:
            print(node.msg)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
