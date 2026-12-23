#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""台架（架空）手动控制链路探针。

单 rclpy 节点：清急停 -> 切 teleop -> 20Hz 发 /cmd_vel_teleop 指定 vx/wz，
同时订阅 /odom（25Hz）与 /diagnostics（1Hz）采样轮速轨迹，判断顿挫来自：
  - 目标/抖振层（ROS）：看 target/effective 是否在跳
  - 固件闭环（GD32）：看实测轮速是否波动/停顿

用法（板端）：
  source /opt/ros/humble/setup.bash && source /root/ros2_ws/install/setup.bash
  python3 chassis_teleop_probe.py --vx 0.18 --wz 0.0 --seconds 3
"""
import argparse
import statistics
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from diagnostic_msgs.msg import DiagnosticArray
from std_srvs.srv import SetBool
from cerberus_msgs.srv import SetMode

TRACK_MM = 324.0


class Probe(Node):
    def __init__(self):
        super().__init__('chassis_teleop_probe')
        self.pub = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.diag_sub = self.create_subscription(
            DiagnosticArray, '/diagnostics', self._on_diag, 50)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self._on_odom, 50)
        self.diag = []
        self.odom = []   # (t, vx_mmps, wz_rads, v_left_mmps, v_right_mmps)

    def _on_diag(self, msg):
        for st in msg.status:
            if st.name != 'chassis_driver: chassis':
                continue
            d = {kv.key: kv.value for kv in st.values}
            self.diag.append(d)

    def _on_odom(self, msg):
        vx = msg.twist.twist.linear.x * 1000.0
        wz = msg.twist.twist.angular.z
        vl = vx - wz * TRACK_MM / 2.0
        vr = vx + wz * TRACK_MM / 2.0
        self.odom.append((time.time(), vx, wz, vl, vr))


def call_future(node, client, req, timeout=3.0):
    fut = client.call_async(req)
    t0 = time.time()
    while not fut.done() and time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.05)
    return fut.result() if fut.done() else None


def moving_stats(series):
    """非零比例、均值、标准差、最长零游程（顿挫判据）。"""
    if not series:
        return '无采样'
    nz = [v for v in series if abs(v) > 5.0]
    zr = 0
    zr_run = 0
    for v in series:
        if abs(v) <= 5.0:
            zr_run += 1
            zr = max(zr, zr_run)
        else:
            zr_run = 0
    return (f'n={len(series)} 非零={len(nz)}/{len(series)} '
            f'均值={statistics.mean(series):.0f} '
            f'标准差={statistics.pstdev(series):.0f} '
            f'范围=[{min(series):.0f},{max(series):.0f}] '
            f'最长零游程={zr}帧')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--vx', type=float, default=0.18)
    ap.add_argument('--wz', type=float, default=0.0)
    ap.add_argument('--seconds', type=float, default=3.0)
    ap.add_argument('--no-clear', action='store_true', help='不清急停/不切模式')
    args = ap.parse_args()

    rclpy.init()
    node = Probe()

    if not args.no_clear:
        cli_estop = node.create_client(SetBool, '/chassis/estop')
        if cli_estop.wait_for_service(timeout_sec=2.0):
            resp = call_future(node, cli_estop, SetBool.Request(data=False))
            print('chassis/estop(false):', resp)
        else:
            print('警告：/chassis/estop 服务不可用')

        cli_mode = node.create_client(SetMode, '/cerberus/mode/set_mode')
        if cli_mode.wait_for_service(timeout_sec=2.0):
            req = SetMode.Request()
            req.mode = 'teleop'
            req.vision_enabled = True
            resp = call_future(node, cli_mode, req)
            print('set_mode(teleop):', resp)
        else:
            print('警告：/cerberus/mode/set_mode 服务不可用')

    t0 = time.time()
    while time.time() - t0 < 1.0:
        rclpy.spin_once(node, timeout_sec=0.05)

    node.diag.clear()
    node.odom.clear()
    twist = Twist()
    twist.linear.x = args.vx
    twist.angular.z = args.wz
    zero = Twist()

    t0 = time.time()
    nxt = t0
    while time.time() - t0 < args.seconds:
        now = time.time()
        if now >= nxt:
            node.pub.publish(twist)
            nxt += 0.05
        rclpy.spin_once(node, timeout_sec=0.005)

    t0 = time.time()
    while time.time() - t0 < 0.5:
        node.pub.publish(zero)
        rclpy.spin_once(node, timeout_sec=0.02)

    print(f'\n===== vx={args.vx} wz={args.wz} 持续 {args.seconds}s =====')
    print(f'/odom 采样 {len(node.odom)} 帧, /diagnostics {len(node.diag)} 帧')
    if node.odom:
        vl = [o[3] for o in node.odom]
        vr = [o[4] for o in node.odom]
        print('左轮实测(m/s→mm/s):', moving_stats(vl))
        print('右轮实测:', moving_stats(vr))
        print('轨迹 (t_rel, vl, vr):')
        t0o = node.odom[0][0]
        for o in node.odom:
            print(f'  {o[0]-t0o:6.2f}s  {o[3]:7.1f} {o[4]:7.1f}')
    if node.diag:
        print('\n/diagnostics 最后 4 帧:')
        for d in node.diag[-4:]:
            print('  state=', d.get('state'), 'tgtL=', d.get('target_left_mmps'),
                  'tgtR=', d.get('target_right_mmps'),
                  'effL=', d.get('effective_left_mmps'),
                  'spdL=', d.get('speed_left_mmps'),
                  'spdR=', d.get('speed_right_mmps'),
                  'dither=', d.get('dither_active'))

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
