#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""手转轮子测减速比（只转一个轮子，读 /odom 的 yaw 变化）。

原理：
  轮距 track=324mm 是已知量（两侧齿盘中心距，可靠）。
  只转左侧（或右侧）轮子 N 圈 → 里程计按差速模型旋转：
    Δyaw = N × (cpr_true / 3120) × (π×D) / track
  其中 D=100.46mm 是齿盘分度圆直径，3120 是固件当前写的每圈计数。
  反推：
    cpr_true = 3120 × |Δyaw| × track / (N × π×D)

  参考（N=10 圈）：
    cpr=3120 (1:60) → |Δyaw| ≈ 9.74 rad (558°)
    cpr=1560 (1:30) → |Δyaw| ≈ 4.87 rad (279°)
    cpr=2340 (1:45) → |Δyaw| ≈ 7.31 rad (419°)
    cpr=4160 (1:80) → |Δyaw| ≈ 12.99 rad (744°)

⚠ 注意：
  - 车轮要【架空】，底盘在 RUN 状态（非急停、链路正常），否则 /odom 不积分。
  - 一定【慢慢转】（每圈约 1 秒或更慢）。转太快轮速可能超 500mm/s，会被
    odom 的尖峰滤波整帧丢弃 → 读数偏小。
  - 只转【一个】轮子（另一个按住不动），转完按 Enter。
  - 如果转错方向或转过了，重跑一次即可。

用法（板端）：
  python3 chassis_turns_probe.py --turns 10
"""
import argparse
import math
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from diagnostic_msgs.msg import DiagnosticArray

WHEEL_CIRC_MM = 3.14159265 * 100.46
TRACK_MM = 324.0
CPR_CUR = 3120.0


class TurnsProbe(Node):
    def __init__(self):
        super().__init__('chassis_turns_probe')
        self.yaws = []
        self.wheelspeed = []
        self.state = None
        self.create_subscription(Odometry, '/odom', self._on_odom, 50)
        self.create_subscription(
            DiagnosticArray, '/diagnostics', self._on_diag, 20)
        # 手转期间必须持续发 0 速度，否则底盘 0.5s 后因命令过期退出 RUN，
        # /odom 就停止积分（会把读数算小好几倍）。
        self.pub_keepalive = self.create_publisher(
            Twist, '/cmd_vel_teleop', 10)
        self._spin_stop = False
        self._spin_thread = None

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaws.append(math.atan2(siny, cosy))
        # 记录 twist 角速度，用于检测本次手转是否触发了 odom 尖峰丢帧
        # 单轮转（另一轮不动）：wz = v/track → 轮速 v = wz*track
        w = msg.twist.twist.angular.z
        self.wheelspeed.append(abs(w) * TRACK_MM)   # 等效单轮速度 mm/s

    def _on_diag(self, msg):
        for st in msg.status:
            if st.name == 'chassis_driver: chassis':
                for kv in st.values:
                    if kv.key == 'state':
                        self.state = kv.value

    def start_spin_thread(self):
        self._spin_stop = False

        def run():
            zero = Twist()
            nxt = time.time()
            while not self._spin_stop and rclpy.ok():
                # 20Hz 发 0 速度保活：否则命令 0.5s 过期 → 退出 RUN → odom 停积分
                now = time.time()
                if now >= nxt:
                    self.pub_keepalive.publish(zero)
                    nxt += 0.05
                rclpy.spin_once(self, timeout_sec=0.01)
        self._spin_thread = threading.Thread(target=run, daemon=True)
        self._spin_thread.start()

    def stop_spin_thread(self):
        self._spin_stop = True
        if self._spin_thread:
            self._spin_thread.join(timeout=1.0)


def yaw_delta(ys):
    """展开后的总转角（弧度）。"""
    if len(ys) < 2:
        return 0.0
    total = 0.0
    for prev, cur in zip(ys, ys[1:]):
        d = cur - prev
        d = (d + math.pi) % (2 * math.pi) - math.pi
        total += d
    return total


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--turns', type=float, default=10.0,
                    help='手转的圈数（只转一个轮子）')
    ap.add_argument('--wait-state', type=float, default=5.0,
                    help='等第一时间拿到底盘状态的最长时间 (s)')
    args = ap.parse_args()

    rclpy.init()
    node = TurnsProbe()

    t0 = time.time()
    while time.time() - t0 < args.wait_state and node.state is None:
        rclpy.spin_once(node, timeout_sec=0.05)
    print(f'底盘状态: {node.state}')
    if node.state is not None and node.state != 'RUN':
        print('⚠ /odom 只在 RUN 状态积分：请先解除急停/确认链路正常，否则读数无效')
    if len(node.yaws) < 2:
        print('⚠ 没收到 /odom 数据')
        rclpy.shutdown()
        return 1

    print(f'\n当前 yaw: {node.yaws[-1]:.3f} rad ({math.degrees(node.yaws[-1]):.1f}°)')
    print(f'\n请把【一个】轮子架空，慢慢手转 {args.turns:g} 圈（另一个不动）')
    print('转完按 Enter ...')

    node.yaws.clear()          # 从「开始转」这一刻起统计
    node.wheelspeed.clear()
    node.start_spin_thread()
    input()
    node.stop_spin_thread()

    dyaw = yaw_delta(node.yaws)
    n_samples = len(node.yaws)
    peak_speed = max(node.wheelspeed) if node.wheelspeed else 0.0
    over = sum(1 for v in node.wheelspeed if v > 500.0)
    node.destroy_node()
    rclpy.shutdown()

    print(f'\n===== 结果 =====')
    print(f'转动期间 /odom 采样 {n_samples} 帧')
    print(f'odom yaw 总转动: {dyaw:+.3f} rad ({math.degrees(dyaw):+.1f}°)')
    print(f'峰值等效轮速: {peak_speed:.0f} mm/s'
          f'{("（>500，有 %d 帧超限会被 odom 丢弃！）" % over) if over else ""}')
    if args.turns and abs(dyaw) > 0.05:
        cpr_est = CPR_CUR * abs(dyaw) * TRACK_MM / (args.turns * WHEEL_CIRC_MM)
        print(f'推算 WHEEL_COUNTS_PER_REV ≈ {cpr_est:.0f}')
        print('常见值：1560=1:30, 2340=1:45, 3120=1:60, 4160=1:80')
        if over:
            print(f'\n⚠ 有 {over} 帧超过 500mm/s 被 odom 丢弃 → 上面的推算偏小，')
            print('   这次读数不能作数。请转慢一点（每圈 ~1s 或更慢）重测。')
    else:
        print('\n⚠ yaw 几乎没变 —— 检查：')
        print('   - 轮子真的转了吗 / 转够圈数了吗')
        print('   - 底盘是 RUN 吗（不是 STOP/ESTOP/DISABLED）')
        print('   - 是不是转太快了（每圈要 ~1s 或更慢）')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
