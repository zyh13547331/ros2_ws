#!/usr/bin/env python3
"""底盘直连测试：绕过跟随，直接给速度，看里程计是否跟着变。

用来区分两件事：
  A. 底盘没问题，是上层（跟随/仲裁/Nav2）没发指令
  B. 指令发出去了，底盘不动（串口/MCU/看门狗/供电）

流程：切 teleop 模式 -> 以 10 Hz 发 /cmd_vel_teleop -> 比对 /odom 位姿。

安全：车会真的走 speed*seconds 米。第一次跑请架空或清空前方 1 m。

用法:
  python3 TOOLS/chassis_test.py --speed 0.10 --seconds 4
  python3 TOOLS/chassis_test.py --speed 0.10 --seconds 4 --linear y   # 横向（麦轮）
  python3 TOOLS/chassis_test.py --speed 0.0  --seconds 4             # 只读，不驱动
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node

from cerberus_msgs.srv import SetMode
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class ChassisTest(Node):
    def __init__(self, args):
        super().__init__('chassis_test')
        self.args = args
        self.odom = None
        self.mux = []
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)
        self.create_subscription(Twist, '/cmd_vel_mux',
                                 lambda m: self.mux.append(abs(m.linear.x)), 20)
        self.pub = self.create_publisher(Twist, args.topic, 10)

    def _on_odom(self, msg):
        self.odom = msg

    def wait_odom(self, timeout=5.0):
        end = time.time() + timeout
        while time.time() < end and self.odom is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.odom


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, default=0.10, help='m/s，0 表示只读不动')
    ap.add_argument('--seconds', type=float, default=4.0)
    ap.add_argument('--topic', default='/cmd_vel_teleop')
    ap.add_argument('--no-mode', action='store_true', help='不切模式（已经是 teleop）')
    args = ap.parse_args()

    rclpy.init()
    node = ChassisTest(args)

    if not args.no_mode:
        cli = node.create_client(SetMode, '/cerberus/mode/set_mode')
        if cli.wait_for_service(timeout_sec=5.0):
            req = SetMode.Request()
            req.mode = 'teleop'
            fut = cli.call_async(req)
            rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
            res = fut.result()
            print(f'切 teleop: {"成功" if res and res.success else "失败"}'
                  f'（{res.message if res else "无响应"}）')
        else:
            print('[WARN] /cerberus/mode/set_mode 服务不在线，先用当前模式测')

    print('等一帧 odom ...')
    first = node.wait_odom()
    if first is None:
        print('[FAIL] 5s 内没有任何 /odom：底盘驱动没起，或串口没通')
        rclpy.shutdown()
        return

    p0 = first.pose.pose.position
    q0 = first.pose.pose.orientation
    yaw0 = yaw_of(q0)
    print(f'起点: x={p0.x:+.4f} y={p0.y:+.4f} yaw={yaw0:+.3f} '
          f'反馈vx={first.twist.twist.linear.x:+.3f}')

    if args.speed > 0.0:
        msg = Twist()
        msg.linear.x = args.speed
        end = time.time() + args.seconds
        sent = 0
        peak = 0.0
        next_tx = time.time()
        next_print = time.time()
        # 必须限速：不限速会把串口下行刷成一秒几千帧，MCU 侧反而收到不完整帧
        while time.time() < end:
            now = time.time()
            if now >= next_tx:
                node.pub.publish(msg)
                sent += 1
                next_tx = now + 0.1
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.odom is not None:
                peak = max(peak, abs(node.odom.twist.twist.linear.x))
            if now >= next_print:
                fb = node.odom.twist.twist.linear.x if node.odom else float('nan')
                print(f'  t={args.seconds - (end - now):4.1f}s  反馈vx={fb:+.3f} m/s')
                next_print = now + 0.5
        # 刹车
        stop = Twist()
        for _ in range(5):
            node.pub.publish(stop)
            rclpy.spin_once(node, timeout_sec=0.05)
        print(f'已发 {sent} 帧 {args.speed:.2f} m/s 到 {args.topic}，'
              f'期间反馈 max|vx|={peak:.3f}')

    time.sleep(0.5)
    last = node.wait_odom()
    p1 = last.pose.pose.position
    yaw1 = yaw_of(last.pose.pose.orientation)
    moved = math.hypot(p1.x - p0.x, p1.y - p0.y)
    dyaw = abs(math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0)))
    print(f'终点: x={p1.x:+.4f} y={p1.y:+.4f} yaw={yaw1:+.3f} '
          f'反馈vx={last.twist.twist.linear.x:+.3f}')
    print(f'位移 {moved:.4f} m，转向 {dyaw:.4f} rad')
    if node.mux:
        print(f'/cmd_vel_mux 采样 {len(node.mux)} 帧，max|vx|={max(node.mux):.3f}')

    expect = args.speed * args.seconds * 0.5
    if args.speed <= 0.0:
        print('[SKIP] 只读模式，没有下发速度')
    elif moved < max(0.02, expect):
        print(f'[FAIL] 指令发了但车没走（期望至少 {expect:.2f} m）：'
              f'问题在底盘侧，不在跟随/Nav2。')
        print('       查：串口 /dev/ttyAMA2 是否被占、MCU 是否 CMD_EXPIRED、'
              '急停是否锁存、电池电压。')
    else:
        print('[OK] 底盘能执行速度指令。')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
