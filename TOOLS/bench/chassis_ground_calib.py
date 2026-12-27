#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""落地标定：用地面真实距离反推 WHEEL_COUNTS_PER_REV / K_SLIP。

⚠ 车会真实行驶，运行前确认：
  - 车已落地、前方至少 3m 通畅
  - 人不要站在行进路线上
  - 出现异常立刻按车上物理急停或 Ctrl+C（脚本收到 SIGINT 会发 0 速度）

原理：
  /odom 的位移 = 固件按 WHEEL_COUNTS_PER_REV 换算出来的
  实际位移用卷尺量。两者之比 = 真实 / 估算校正系数：
    ratio = odom_dist / real_dist
    WHEEL_COUNTS_PER_REV_true = 3120 * ratio
    （odom 算少了 → ratio>1 → 真实每圈计数更多）

用法（板端）：
  python3 chassis_ground_calib.py --vx 0.15 --seconds 8
  然后输入实测距离：--real 1.42
"""
import argparse
import math
import statistics
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool
from cerberus_msgs.srv import SetMode


class GroundProbe(Node):
    def __init__(self):
        super().__init__('chassis_ground_calib')
        self.pub = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.sub = self.create_subscription(
            Odometry, '/odom', self._on_odom, 50)
        self.odom = []   # (t, x, y)

    def _on_odom(self, msg):
        self.odom.append((time.time(),
                          msg.pose.pose.position.x,
                          msg.pose.pose.position.y))


def call_future(node, client, req, timeout=3.0):
    fut = client.call_async(req)
    t0 = time.time()
    while not fut.done() and time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.05)
    return fut.result() if fut.done() else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--vx', type=float, default=0.15,
                    help='直行速度 (m/s)')
    ap.add_argument('--seconds', type=float, default=8.0,
                    help='行驶时间 (s)')
    ap.add_argument('--real', type=float, default=0.0,
                    help='实测地面距离 (m)，量完后重跑并带上这个值')
    ap.add_argument('--no-setup', action='store_true')
    args = ap.parse_args()

    rclpy.init()
    node = GroundProbe()

    if not args.no_setup:
        cli_estop = node.create_client(SetBool, '/chassis/estop')
        if cli_estop.wait_for_service(timeout_sec=3.0):
            print('清急停:',
                  call_future(node, cli_estop, SetBool.Request(data=False)))
        cli_mode = node.create_client(SetMode, '/cerberus/mode/set_mode')
        if cli_mode.wait_for_service(timeout_sec=3.0):
            req = SetMode.Request()
            req.mode = 'teleop'
            req.vision_enabled = False
            print('切 teleop:', call_future(node, cli_mode, req))
        else:
            print('警告：set_mode 不可用，需先切到 teleop 模式')

    # 等 1s 让指令链路就绪，并清空缓存（此时车还没动）
    time.sleep(1.0)
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.02)
    node.odom.clear()

    twist = Twist()
    twist.linear.x = args.vx
    zero = Twist()

    print(f'\n开始直行 {args.vx:.2f} m/s × {args.seconds:.1f}s ...')
    t_start = time.time()
    nxt = t_start
    try:
        while time.time() - t_start < args.seconds:
            now = time.time()
            if now >= nxt:
                node.pub.publish(twist)
                nxt += 0.05      # 20Hz
            rclpy.spin_once(node, timeout_sec=0.005)
    except KeyboardInterrupt:
        print('\n收到 Ctrl+C，停车')
    finally:
        # 发 0 速度并保持 1s，确保车停稳
        t0 = time.time()
        while time.time() - t0 < 1.0:
            node.pub.publish(zero)
            rclpy.spin_once(node, timeout_sec=0.02)

    samples = list(node.odom)
    node.destroy_node()
    rclpy.shutdown()

    if not samples:
        print('没有 /odom 数据')
        return 1

    # 用首尾位姿算位移（含方向）
    x0, y0 = samples[0][1], samples[0][2]
    x1, y1 = samples[-1][1], samples[-1][2]
    dist = math.hypot(x1 - x0, y1 - y0)
    # 行程时间
    dur = samples[-1][0] - samples[0][0]

    print(f'\n===== 结果 =====')
    print(f'/odom 采样 {len(samples)} 帧, 用时 {dur:.2f}s')
    print(f'/odom 位移: {dist:.3f} m (Δx={x1-x0:.3f}, Δy={y1-y0:.3f})')
    print(f'理论速度: {args.vx:.2f} m/s × {dur:.2f}s = {args.vx*dur:.3f} m')
    print(f'实际平均速度: {dist/dur:.3f} m/s')

    if args.real > 0:
        ratio = dist / args.real
        print(f'\n实测地面距离: {args.real:.3f} m')
        print(f'odom / 实际 = {ratio:.4f}')
        print(f'建议 WHEEL_COUNTS_PER_REV = 3120 × {ratio:.4f} '
              f'= {3120 * ratio:.1f}')
        print(f'（当前值 3120，比例 {abs(ratio-1)*100:.2f}% 偏差）')
    else:
        print('\n量完实际距离后，用 --real <米> 重跑本脚本即可算出标定值')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
