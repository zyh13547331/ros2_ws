#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""台架（架空）底盘速度扫描标定。

在 teleop 模式下按阶梯下发 /cmd_vel_teleop（阶梯之间停 0.8s），
采 /odom(25Hz) 反算左右轮实测速度 + /odometry/filtered 的 yaw 变化，
输出每一档的稳态均值/超调/上升时间，以及死区、最大速度、原地转向角速度。

用法（板端，架空车轮）：
  python3 chassis_calib_sweep.py --mode linear
  python3 chassis_calib_sweep.py --mode angular
"""
import argparse
import math
import statistics
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool
from cerberus_msgs.srv import SetMode

TRACK_MM = 324.0


class Probe(Node):
    def __init__(self):
        super().__init__('chassis_calib_sweep')
        self.pub = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self._on_odom, 50)
        self.filt_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self._on_filt, 50)
        self.odom = []    # (t, vl, vr, wz)
        self.yaw = []     # (t, yaw)

    def _on_odom(self, msg):
        vx = msg.twist.twist.linear.x * 1000.0
        wz = msg.twist.twist.angular.z
        self.odom.append((
            time.time(), vx - wz * TRACK_MM / 2.0, vx + wz * TRACK_MM / 2.0, wz))

    def _on_filt(self, msg):
        q = msg.pose.pose.orientation
        # yaw from quaternion
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw.append((time.time(), math.atan2(siny, cosy)))


def call_future(node, client, req, timeout=3.0):
    fut = client.call_async(req)
    t0 = time.time()
    while not fut.done() and time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.05)
    return fut.result() if fut.done() else None


def spin_for(node, seconds, twist=None, zero=None, hz=20.0):
    """发布 twist 指定秒数，然后发 zero 0.8s。"""
    t0 = time.time()
    nxt = t0
    while time.time() - t0 < seconds:
        now = time.time()
        if twist is not None and now >= nxt:
            node.pub.publish(twist)
            nxt += 1.0 / hz
        rclpy.spin_once(node, timeout_sec=0.005)
    if zero is not None:
        t0 = time.time()
        while time.time() - t0 < 0.8:
            node.pub.publish(zero)
            rclpy.spin_once(node, timeout_sec=0.02)


def setup(node):
    cli_estop = node.create_client(SetBool, '/chassis/estop')
    if cli_estop.wait_for_service(timeout_sec=3.0):
        print('chassis/estop(false):',
              call_future(node, cli_estop, SetBool.Request(data=False)))
    else:
        print('警告：/chassis/estop 不可用')
    cli_mode = node.create_client(SetMode, '/cerberus/mode/set_mode')
    if cli_mode.wait_for_service(timeout_sec=3.0):
        req = SetMode.Request()
        req.mode = 'teleop'
        req.vision_enabled = False
        print('set_mode(teleop):', call_future(node, cli_mode, req))
    else:
        print('警告：/cerberus/mode/set_mode 不可用')


def linear_sweep(node, args):
    zero = Twist()
    print(f'\n{"cmd":>6} {"measL":>7} {"measR":>7} {"误差L":>7} '
          f'{"超调%":>6} {"上升s":>6} {"稳态σ":>6}')
    rows = []
    for vx in args.values:
        node.odom.clear()
        tw = Twist()
        tw.linear.x = vx
        spin_for(node, args.hold, tw, zero)
        samples = list(node.odom)
        if len(samples) < 5:
            print(f'{vx:6.2f}   采样不足')
            continue
        t0 = samples[0][0]
        vl = [s[1] for s in samples]
        vr = [s[2] for s in samples]
        # 稳态段：hold 结束前 1.2s（不含松手减速段）
        steady = [s for s in samples
                  if args.hold - 1.2 <= (s[0] - t0) <= args.hold]
        if len(steady) < 3:
            steady = samples[-5:]
        ml = statistics.mean([s[1] for s in steady])
        mr = statistics.mean([s[2] for s in steady])
        sd = statistics.pstdev([s[1] for s in steady])
        tgt = vx * 1000.0
        err = ml - tgt
        peak = max(max(vl), max(vr))
        overshoot = (peak - tgt) / tgt * 100.0 if tgt else 0.0
        # 上升时间：首次达到 90% 目标的时刻
        rise = None
        for s in samples:
            if abs(s[1]) >= 0.9 * abs(tgt) or abs(s[2]) >= 0.9 * abs(tgt):
                rise = s[0] - t0
                break
        rows.append((vx, ml, mr, err, overshoot, rise, sd))
        print(f'{vx:6.2f} {ml:7.0f} {mr:7.0f} {err:+7.0f} {overshoot:6.1f} '
              f'{(rise if rise is not None else -1):6.2f} {sd:6.1f}')
    print('\n--- 小结 ---')
    moving = [r for r in rows if max(abs(r[1]), abs(r[2])) > 15]
    if moving:
        print(f'首次起转指令: vx={moving[0][0]:.2f} m/s '
              f'(轮速 {moving[0][1]:.0f}/{moving[0][2]:.0f} mm/s)')
        top = rows[-1]
        print(f'最大指令 {top[0]:.2f} → 实测 {top[1]:.0f}/{top[2]:.0f} mm/s')
    return rows


def angular_sweep(node, args):
    zero = Twist()
    print(f'\n{"cmdW":>6} {"odomW":>7} {"yawW":>7} {"持续s":>6}')
    rows = []
    for wz in args.values:
        node.odom.clear()
        node.yaw.clear()
        tw = Twist()
        tw.angular.z = wz
        # 用 180° 的角度目标不可行，固定时长
        spin_for(node, args.hold, tw, zero)
        ys = list(node.yaw)
        os_ = list(node.odom)
        if len(ys) < 4 or len(os_) < 4:
            print(f'{wz:6.2f}   采样不足')
            continue
        # yaw rate: unwrap
        unw = [ys[0][1]]
        for _, y in ys[1:]:
            d = y - unw[-1]
            d = (d + math.pi) % (2 * math.pi) - math.pi
            unw.append(unw[-1] + d)
        dur = ys[-1][0] - ys[0][0]
        yaw_rate = (unw[-1] - unw[0]) / dur if dur > 0 else 0.0
        steady = [s for s in os_ if s[0] - os_[0][0] >= args.hold - 1.2]
        if len(steady) < 3:
            steady = os_[-5:]
        ow = statistics.mean([s[3] for s in steady])
        rows.append((wz, ow, yaw_rate))
        print(f'{wz:6.2f} {ow:7.3f} {yaw_rate:7.3f} {dur:6.2f}')
    print('\n--- 小结 ---')
    if rows:
        ratios = [r[2] / r[0] for r in rows if abs(r[0]) > 1e-6]
        print('yaw/odom 比值:', [f'{x:.2f}' for x in ratios])
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=['linear', 'angular'], default='linear')
    ap.add_argument('--values', default='')
    ap.add_argument('--hold', type=float, default=3.0)
    ap.add_argument('--no-setup', action='store_true')
    args = ap.parse_args()
    if not args.values:
        args.values = ([0.04, 0.06, 0.08, 0.10, 0.12, 0.15, 0.18, 0.22,
                        0.26, 0.30, 0.40, 0.50] if args.mode == 'linear'
                       else [0.2, 0.4, 0.6, 0.8])
    else:
        args.values = [float(x) for x in args.values.split(',')]

    rclpy.init()
    node = Probe()
    if not args.no_setup:
        setup(node)
        time.sleep(1.2)
    spin_for(node, 0.5)
    if args.mode == 'linear':
        linear_sweep(node, args)
    else:
        angular_sweep(node, args)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
