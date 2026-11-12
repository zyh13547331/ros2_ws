#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""录制前 3 秒预检：确认人真的在画面里、跟随真的在跑。

为什么需要它
------------
没有预检时会录出 90 秒的“静止风景”：跟随节点拿不到人 → 不提交 Nav2 目标 →
`/cmd_vel` 一条消息都没有 → 车不动，但 bag 看起来一切正常（话题全在、帧率也高），
指标算出来 dist_total=0、max_accel=0，两组数据完全无法比较。
这类废数据在事后只能靠翻 bag 才能发现，所以放在录制之前拦。

用法
----
  python3 TOOLS/preflight.py                # 跟随场景默认要看到 person
  python3 TOOLS/preflight.py --seconds 5
  python3 TOOLS/preflight.py --no-person-required   # 纯导航/静态场景

退出码：0 通过，1 不通过（record_run.sh 会据此中止）。
"""

import argparse
import math
import sys
import time

import rclpy
from cerberus_msgs.msg import DetectionArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

TRACKS = '/cerberus/tracks'
DETECTIONS = '/cerberus/detections'
MUX = '/cmd_vel_mux'
MODE = '/cerberus/mode/state'


class Preflight(Node):

    def __init__(self):
        super().__init__('preflight')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.classes = {}
        self.mode = ''
        self.max_vx = 0.0
        self.max_wz = 0.0
        self.mux_msgs = 0
        # 实际运动：只看 cmd_vel 是不够的 —— 指令发出去而底盘不执行时，
        # 预检会错误地“通过”，然后白录 90 秒。必须用 odom 实证。
        self.odom_pts = []
        self.odom_fb = 0.0
        # 原地转向时 linear.x 和位移都≈0，但底盘确实在执行。
        # 只看 vx 会把“正在转身找人”误判成“底盘不动”，所以也记录 wz。
        self.odom_fw = 0.0
        self.det_frames = 0
        self.track_frames = 0

        self.create_subscription(DetectionArray, DETECTIONS,
                                 lambda m: self._on_det(m, False), 10)
        self.create_subscription(DetectionArray, TRACKS,
                                 lambda m: self._on_det(m, True), 10)
        self.create_subscription(Twist, MUX, self._on_twist, 10)
        self.create_subscription(String, MODE, self._on_mode, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)

    def _on_det(self, msg, from_tracks):
        if from_tracks:
            self.track_frames += 1
        else:
            self.det_frames += 1
        for det in msg.detections:
            name = str(det.class_name).strip().lower() or '?'
            self.classes[name] = self.classes.get(name, 0) + 1

    def _on_twist(self, msg):
        self.mux_msgs += 1
        self.max_vx = max(self.max_vx, abs(float(msg.linear.x)))
        self.max_wz = max(self.max_wz, abs(float(msg.angular.z)))

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        self.odom_pts.append((p.x, p.y))
        self.odom_fb = max(self.odom_fb, abs(float(msg.twist.twist.linear.x)))
        self.odom_fw = max(self.odom_fw, abs(float(msg.twist.twist.angular.z)))

    def odom_span(self):
        if len(self.odom_pts) < 2:
            return 0.0
        x0, y0 = self.odom_pts[0]
        return max(math.hypot(x - x0, y - y0) for x, y in self.odom_pts)

    def _on_mode(self, msg):
        self.mode = str(msg.data).strip()

    def tf_ok(self):
        """TF 会偶发断裂，不能只看一次。

        实测在 3 核板上：AMCL 全局重定位后位姿跳变、或 scan 回调被 CPU 拖延时，
        map->odom 会短暂缺失，此时 tf2 会报 "they are not part of the same tree"。
        单次 lookup(0.3s) 的误判率相当高，这里重试 5 轮、每轮等 1 秒。
        """
        last_error = ''
        for _ in range(5):
            try:
                self.tf_buffer.lookup_transform(
                    'map', 'base_footprint', Time(), Duration(seconds=1.0))
                return True
            except TransformException as exc:
                last_error = str(exc)
                rclpy.spin_once(self, timeout_sec=0.3)
        self.tf_error = last_error
        return False


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=4.0,
                        help='采样时长，必须大于一轮检测周期')
    parser.add_argument('--no-person-required', action='store_true',
                        help='纯导航/静态场景，不要求画面里有人')
    parser.add_argument('--min-vx', type=float, default=0.05,
                        help='要求出现的最小 |vx|，默认 0.05；0 表示不检查')
    args = parser.parse_args()

    rclpy.init()
    node = Preflight()
    node.tf_error = ''
    deadline = time.monotonic() + args.seconds
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    problems = []
    warns = []

    print(f'模式          : {node.mode or "(无)"}')
    print(f'检测帧/跟踪帧 : {node.det_frames} / {node.track_frames}')
    print(f'识别到的类别  : ' + ('，'.join(
        f'{k}x{v}' for k, v in sorted(node.classes.items(),
                                     key=lambda kv: -kv[1])) or '（无）'))
    print(f'cmd_vel_mux   : {node.mux_msgs} 帧，max|vx|={node.max_vx:.3f} m/s，'
          f'max|wz|={node.max_wz:.3f} rad/s')
    print(f'odom 实际运动 : 位移 {node.odom_span():.3f} m，'
          f'反馈 max|vx|={node.odom_fb:.3f} m/s，max|wz|={node.odom_fw:.3f} rad/s')
    print(f'map->base     : ' + ('OK' if node.tf_ok() else
                                 f'失败（{node.tf_error}）'))

    if node.det_frames == 0:
        problems.append('没有任何检测帧：视觉节点没跑，或相机没出图')
    if node.track_frames == 0:
        warns.append('没有跟踪帧：ByteTrack 没起，跟随会退化到无 ID 判据')
    if not node.tf_ok():
        problems.append('map->base_footprint 不可用：定位没起来，Nav2 无法规划')
    if not args.no_person_required and 'person' not in node.classes:
        problems.append('画面里没有 person：跟随会一直停在搜索/丢失状态，车不会动')
    if node.mode and node.mode != 'follow' and not args.no_person_required:
        warns.append(f'当前模式是 {node.mode}，不是 follow（跟随不会生效）')
    # 人偏在一侧时 follow 会原地转向（linear=0、angular≠0），这算正常跟随，
    # 不能只卡 vx，否则会把“正在转身找人”误判成“车不会动”。
    if args.min_vx > 0.0 and node.max_vx < args.min_vx and node.max_wz < 0.10:
        problems.append(f'|vx|={node.max_vx:.3f}、|wz|={node.max_wz:.3f}，'
                        f'车既不走也不转')
    elif (node.mux_msgs and node.odom_span() < 0.02
          and node.odom_fb < 0.02 and node.odom_fw < 0.05):
        # 指令有、但里程计一动不动 —— 底盘没执行，光看 cmd_vel 会误判为通过。
        # 注意要放行“原地转向”：此时位移和 vx 都≈0，但 wz 不为零。
        problems.append('指令已下发，但 odom 位移、反馈线速度与角速度都近似 0：'
                        '底盘没有执行（串口/MCU/电机供电/急停）')

    for warn in warns:
        print(f'[WARN] {warn}')
    for problem in problems:
        print(f'[FAIL] {problem}')

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    if problems:
        print('\n预检不通过。按上面提示调整后重试，或加 --force 跳过。')
        sys.exit(1)
    print('\n预检通过。')
    sys.exit(0)


if __name__ == '__main__':
    main()
