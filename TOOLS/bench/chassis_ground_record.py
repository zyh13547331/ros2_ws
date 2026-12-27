#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""手动遥控时被动记录 /odom 位移，用于落地标定（不发任何运动指令）。

用法（板端，车已落地）：
  1) 先记下起点位置（地上做记号）
  2) python3 chassis_ground_record.py
  3) 用网页/手机遥控走一段直线（尽量用中/快档，避免低速死区）
  4) 车停下后按 Ctrl+C
  5) 用卷尺量起点到终点的直线距离，再用 --real 重跑算校正系数

或者直接看输出里的「odom 位移」和「实际距离」自己算：
  ratio = odom_displacement / real_distance
  WHEEL_COUNTS_PER_REV_true = 3120 * ratio
"""
import argparse
import math
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class Recorder(Node):
    def __init__(self):
        super().__init__('chassis_ground_record')
        self.samples = []      # (t, x, y, vx_mmps, wz)
        self.create_subscription(Odometry, '/odom', self._on_odom, 50)

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        self.samples.append((time.time(), p.x, p.y,
                             msg.twist.twist.linear.x * 1000.0,
                             msg.twist.twist.angular.z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--real', type=float, default=0.0,
                    help='实测直线距离 (m)，带上即可算出校正系数')
    ap.add_argument('--counts-per-rev', type=float, default=3120.0,
                    help='当前固件用的每圈计数（默认 3120）')
    args = ap.parse_args()

    rclpy.init()
    node = Recorder()
    stop = {'flag': False}

    def _sig(_s, _f):
        stop['flag'] = True
    signal.signal(signal.SIGINT, _sig)

    print('开始记录 /odom（Ctrl+C 结束）...')
    print('用网页遥控走一段直线，走完按 Ctrl+C')
    t0 = time.time()
    while not stop['flag']:
        rclpy.spin_once(node, timeout_sec=0.1)

    samples = node.samples
    node.destroy_node()
    rclpy.shutdown()

    if len(samples) < 2:
        print('采样不足（/odom 没数据？）')
        return 1

    x0, y0 = samples[0][1], samples[0][2]
    x1, y1 = samples[-1][1], samples[-1][2]
    dist = math.hypot(x1 - x0, y1 - y0)
    dur = samples[-1][0] - samples[0][0]
    # 行驶段（|vx|>10 的那部分）平均速度
    moving = [s for s in samples if abs(s[3]) > 10.0]
    print(f'\n===== 记录结果 =====')
    print(f'采样 {len(samples)} 帧，总时长 {dur:.2f}s')
    print(f'odom 位移: {dist:.3f} m  (Δx={x1-x0:.3f}, Δy={y1-y0:.3f})')
    if moving:
        print(f'运动中帧数: {len(moving)}/{len(samples)}，'
              f'平均 |vx| = {sum(abs(s[3]) for s in moving)/len(moving):.0f} mm/s')

    # 落盘，方便量完距离后单独算，不必再让车走一次
    try:
        import json
        with open('/tmp/ground_calib_last.json', 'w') as f:
            json.dump({'odom_dist_m': dist, 'duration_s': dur,
                       'samples': len(samples),
                       'counts_per_rev': args.counts_per_rev}, f)
        print('已保存 /tmp/ground_calib_last.json')
    except OSError:
        pass

    if args.real > 0:
        ratio = dist / args.real
        print(f'\n实测距离: {args.real:.3f} m')
        print(f'ratio = odom / 实际 = {ratio:.4f}')
        print(f'建议 WHEEL_COUNTS_PER_REV = {args.counts_per_rev:.0f} × {ratio:.4f} '
              f'= {args.counts_per_rev * ratio:.1f}')
        print(f'（偏差 {abs(ratio - 1) * 100:.2f}%）')
    else:
        print('\n量完实际距离后，用 --calc 算（不需要再走一次）：')
        print('  python3 chassis_ground_calib_calc.py --real <米>')
        print('或者自己算：ratio = odom 位移 / 实际距离，'
              '每圈计数 = 3120 × ratio')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
