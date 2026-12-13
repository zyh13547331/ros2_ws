#!/usr/bin/env python3
"""诊断「到点走弧线」：对比规划路径 / 平滑路径 / 实际轨迹。

用法（板端）：
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash
    unset ROS_DOMAIN_ID
    python3 nav_arc_probe.py [目标相对距离=0.8] [目标相对侧偏=0.0]

输出三样东西：
  1. /plan        —— NavFn 原始折线（是否本身就弯）
  2. /plan_smoothed —— SimpleSmoother 之后（是否被磨弯）
  3. 实际轨迹      —— 车真实走过的点

以及每条的「最大横向偏离直线」，这样能直接看出弯是从哪一层引入的。
"""
import json
import math
import sys
import time

import rclpy
import tf2_ros
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String


def path_pts(msg):
    return [(p.pose.position.x, p.pose.position.y) for p in msg.poses]


def max_deviation(pts):
    """所有点到「首尾连线」的最大垂直距离。"""
    if len(pts) < 3:
        return 0.0
    x0, y0 = pts[0]
    x1, y1 = pts[-1]
    dx, dy = x1 - x0, y1 - y0
    norm = math.hypot(dx, dy)
    if norm < 1e-6:
        return 0.0
    worst = 0.0
    for x, y in pts:
        # 点到直线距离
        d = abs(dy * (x - x0) - dx * (y - y0)) / norm
        worst = max(worst, d)
    return worst


def path_len(pts):
    return sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
               for i in range(len(pts) - 1))


def main():
    dist = float(sys.argv[1]) if len(sys.argv) > 1 else 0.8
    lat = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0

    rclpy.init()
    n = Node('nav_arc_probe')
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, n)

    plans = {}
    traj = []

    def on_plan(tag):
        def cb(msg):
            plans[tag] = path_pts(msg)
        return cb

    n.create_subscription(Path, '/plan', on_plan('raw'), 10)
    n.create_subscription(Path, '/plan_smoothed', on_plan('smoothed'), 10)
    # 实际轨迹：用 /cmd_vel_mux 的时间点配合 TF 采样不可靠，
    # 直接按固定频率记 TF 位置。
    pub = n.create_publisher(String, '/cerberus/local_command', 10)

    t = time.time()
    while time.time() - t < 4:
        rclpy.spin_once(n, timeout_sec=0.05)

    tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
    sx = tf.transform.translation.x
    sy = tf.transform.translation.y
    # 目标点：车头方向偏 lat，前方 dist
    q = tf.transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                     1 - 2 * (q.y * q.y + q.z * q.z))
    gx = sx + dist * math.cos(yaw) - lat * math.sin(yaw)
    gy = sy + dist * math.sin(yaw) + lat * math.cos(yaw)

    print('起点 (%.2f, %.2f) yaw=%.1f°' % (sx, sy, math.degrees(yaw)))
    print('目标 (%.2f, %.2f)  距离=%.2fm 侧偏=%.2fm' % (gx, gy, dist, lat))
    print('直线长度 = %.3f m' % math.hypot(gx - sx, gy - sy))
    print()

    pub.publish(String(data=json.dumps({
        'msg_id': 'arc%d' % int(time.time()),
        'command_type': 'nav.goto_indoor',
        'payload': {'x': gx, 'y': gy, 'frame_id': 'map'},
    })))

    t0 = time.time()
    next_sample = 0.0
    while time.time() - t0 < 70:
        rclpy.spin_once(n, timeout_sec=0.02)
        el = time.time() - t0
        if el >= next_sample:
            next_sample = el + 0.2
            try:
                tf = buf.lookup_transform('map', 'base_footprint',
                                          rclpy.time.Time())
                traj.append((tf.transform.translation.x,
                             tf.transform.translation.y))
            except Exception:
                pass

    print('=== 路径形状分析（最大横向偏离直线）===')
    for tag, label in (('raw', '/plan        原始'), ('smoothed', '/plan_smoothed 平滑')):
        pts = plans.get(tag) or []
        if not pts:
            print('%s: 无数据' % label)
            continue
        print('%s: %3d 点  长度=%.3fm  最大横偏=%.3fm'
              % (label, len(pts), path_len(pts), max_deviation(pts)))

    if traj:
        # 实际轨迹的横向偏离：以 起点->终点 为基准
        dev = max_deviation([(sx, sy)] + traj + [(gx, gy)])
        print('实际轨迹        : %3d 点  长度=%.3fm  最大横偏=%.3fm'
              % (len(traj), path_len(traj), dev))
        ex, ey = traj[-1]
        print('最终位置 (%.2f, %.2f)  到点误差=%.3fm'
              % (ex, ey, math.hypot(ex - gx, ey - gy)))
    else:
        print('实际轨迹: 无数据')


if __name__ == '__main__':
    main()