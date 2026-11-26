#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""底盘现场检查工具（迁移/标定/排障用）。

为什么单独做成本工具：
  调试时反复手敲的三件事（看诊断、扫速度看死区、验急停）散在临时脚本里，
  过后就找不到了。底盘换板/换固件/重新标定时这些数据必须重新采一遍，
  所以固化成一个入口。

走的链路是「整车真实通路」，不是直连串口：
    /cmd_vel_teleop -> mode_manager 仲裁 -> /cmd_vel_mux -> chassis_driver
所以它同时验证了仲裁器和串口。要绕开仲裁器直接发串口，见文件末尾说明。

用法（必须先 source ROS 环境）：
    source /opt/ros/humble/setup.bash && source install/setup.bash

    python3 TOOLS/chassis_check.py diag
        # 打印一帧底盘诊断（state/flags/目标轮速/实际轮速/故障码）

    python3 TOOLS/chassis_check.py ramp --speeds 0.08,0.10,0.12,0.15,0.25
        # 逐档下发，打印「指令 -> 目标轮速 -> 实际轮速」
        # 用于测轮速死区、左右对称性

    python3 TOOLS/chassis_check.py estop
        # 急停锁存 -> 解除，确认底盘能正确响应

    python3 TOOLS/chassis_check.py log
        # 抓 30s 底盘诊断，打印 seq/recovery 相关计数变化

注意：
  * ramp / estop 会让轮子真转，车必须悬空或前方留足空间。
  * 结束时会发 0 速度并把模式切回 idle。
  * 低于 100mm/s 的目标会被 chassis_driver 的死区补偿抬到 110mm/s，
    这是预期行为（见 velocity_intent.py 的 wheel_deadband_mmps）。
"""

import argparse
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_srvs.srv import SetBool

try:
    from cerberus_msgs.srv import SetMode
except ImportError:  # 没 source workspace
    print('找不到 cerberus_msgs，请先 source install/setup.bash', file=sys.stderr)
    raise

KEYS = ('state', 'flags', 'target_left_mmps', 'target_right_mmps',
        'speed_left_mmps', 'speed_right_mmps', 'speed_trustworthy',
        'cmd_vel_age_s', 'fault_code', 'reset_reason', 'seq',
        'down_seq', 'rx_err_cnt', 'tx_drop_cnt', 'batt_v', 'batt_pct')


class ChassisCheck(Node):
    def __init__(self):
        super().__init__('chassis_check')
        self.pub = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.diag = {}
        self.diag_count = 0
        self.create_subscription(DiagnosticArray, '/diagnostics',
                                 self._on_diag, 10)
        self.mode_cli = self.create_client(SetMode, '/cerberus/mode/set_mode')

    # ---- 回调 ----
    def _on_diag(self, msg):
        for status in msg.status:
            if status.name.startswith('chassis_driver'):
                self.diag = {kv.key: kv.value for kv in status.values}
                self.diag_count += 1

    # ---- 底层动作 ----
    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def set_mode(self, mode):
        if not self.mode_cli.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('/cerberus/mode/set_mode 不可用')
            return False
        future = self.mode_cli.call_async(SetMode.Request(mode=mode))
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        res = future.result()
        print(f'  模式 -> {mode}: {res.message}')
        return bool(res.success)

    def stream(self, vx, wz, seconds, sample=True):
        """按 50Hz 持续下发并等待结论；返回期间峰值轮速。"""
        twist = Twist()
        twist.linear.x = float(vx)
        twist.angular.z = float(wz)
        start = self.diag_count
        peak = 0
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.pub.publish(twist)
            rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(0.02)
            try:
                peak = max(peak, abs(int(float(
                    self.diag.get('speed_left_mmps') or 0))))
            except ValueError:
                pass
            # 至少拿到两帧新诊断再收工，保证读到的是稳定值而不是起步瞬间
            if sample and self.diag_count - start >= 2 and \
                    time.monotonic() > end - 0.6:
                break
        return peak

    def stop(self):
        twist = Twist()
        for _ in range(30):
            self.pub.publish(twist)
            rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(0.025)


def _fmt(diag, keys=KEYS):
    out = []
    for key in keys:
        if key in diag:
            out.append(f'{key}={diag[key]}')
    return '  '.join(out)


def cmd_diag(node):
    node.spin_for(3.0)
    if not node.diag:
        print('没收到 chassis_driver 的诊断 —— 底盘驱动没起？话题名不对？')
        return 1
    for key in KEYS:
        if key in node.diag:
            print(f'  {key:20s} {node.diag[key]}')
    return 0


def cmd_ramp(node, speeds, hold, gap):
    node.spin_for(2.0)
    if node.set_mode('teleop') is False:
        return 1
    node.spin_for(0.5)
    print(f'{"指令":>8} {"目标L/R":>12} {"实际L/R":>12} {"峰值":>6}')
    for speed in speeds:
        peak = node.stream(speed, 0.0, hold)
        diag = node.diag
        print(f'{speed*1000:7.0f}  '
              f'{diag.get("target_left_mmps")}/{diag.get("target_right_mmps"):>4}'
              f'  {diag.get("speed_left_mmps")}/{diag.get("speed_right_mmps"):>4}'
              f'  {peak:6d}')
        node.stop()
        node.spin_for(gap)
    node.stop()
    node.set_mode('idle')
    return 0


def cmd_estop(node):
    node.spin_for(2.0)
    cli = node.create_client(SetBool, '/chassis/estop')
    if not cli.wait_for_service(timeout_sec=5.0):
        print('  /chassis/estop 服务不可用')
        return 1
    node.set_mode('follow')
    node.spin_for(0.5)

    print('  锁存急停…')
    future = cli.call_async(SetBool.Request(data=True))
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
    res = future.result()
    print(f'  estop(True): success={res.success} {res.message}')
    node.spin_for(1.0)
    print('  诊断：', _fmt(node.diag, ('state', 'flags')))

    print('  解除急停…')
    future = cli.call_async(SetBool.Request(data=False))
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
    res = future.result()
    print(f'  estop(False): success={res.success} {res.message}')
    node.spin_for(1.0)
    print('  诊断：', _fmt(node.diag, ('state', 'flags')))
    node.set_mode('idle')
    return 0


def cmd_move(node, vx, wz, seconds):
    node.spin_for(2.0)
    if node.set_mode('teleop') is False:
        return 1
    node.spin_for(0.5)
    print(f'  下发 vx={vx} wz={wz} 持续 {seconds}s …')
    peak = node.stream(vx, wz, seconds)
    print('  诊断：', _fmt(node.diag))
    print(f'  峰值轮速 {peak} mm/s')
    node.stop()
    node.set_mode('idle')
    return 0


def main():
    parser = argparse.ArgumentParser(description='底盘现场检查工具')
    sub = parser.add_subparsers(dest='cmd', required=True)

    sub.add_parser('diag', help='打印一帧底盘诊断')
    sub.add_parser('estop', help='急停锁存/解除')

    ramp = sub.add_parser('ramp', help='扫速度看死区与左右对称')
    ramp.add_argument('--speeds', default='0.08,0.10,0.12,0.15,0.25',
                      help='逗号分隔的 m/s')
    ramp.add_argument('--hold', type=float, default=4.0, help='每档持续 s')
    ramp.add_argument('--gap', type=float, default=2.0, help='档间停车 s')

    move = sub.add_parser('move', help='下发一段直线/转向')
    move.add_argument('--vx', type=float, default=0.15, help='m/s')
    move.add_argument('--wz', type=float, default=0.0, help='rad/s')
    move.add_argument('--seconds', type=float, default=3.0)

    args = parser.parse_args()
    rclpy.init()
    node = ChassisCheck()
    try:
        if args.cmd == 'diag':
            code = cmd_diag(node)
        elif args.cmd == 'estop':
            code = cmd_estop(node)
        elif args.cmd == 'move':
            code = cmd_move(node, args.vx, args.wz, args.seconds)
        else:
            speeds = [float(x) for x in args.speeds.split(',') if x.strip()]
            code = cmd_ramp(node, speeds, args.hold, args.gap)
    finally:
        try:
            node.stop()
        except Exception:      # noqa: BLE001 - 退出路径上尽力而为
            pass
        node.destroy_node()
        rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
