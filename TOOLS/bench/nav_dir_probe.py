#!/usr/bin/env python3
"""对比「目标在车前方 / 侧方 / 后方」时车实际走的轨迹形状。

背景：本车 min_vel_x=0.0（不能倒车），转角又被底盘死区量化成 10° 一步。
所以当目标不在车头正前方时，车只能「边走边转」画过去 —— 这是运动学必然，
不是参数问题。

用法（板端）：
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash
    unset ROS_DOMAIN_ID
    python3 nav_dir_probe.py

对每个相对方位（0°/90°/180°）发一个 0.7m 的目标，
记录实际轨迹相对「起点->终点直线」的最大横向偏离，以及路径长度比。
"""
import json
import math
import time

import rclpy
import tf2_ros
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String

DIST = 0.7
CASES = [('前方 0°', 0.0), ('右侧 -90°', -90.0), ('后方 180°', 180.0)]


def dev(P):
    """最大横向偏离「首尾连线」。"""
    if len(P) < 3:
        return 0.0
    x0, y0 = P[0]
    x1, y1 = P[-1]
    dx, dy = x1 - x0, y1 - y0
    nm = math.hypot(dx, dy)
    if nm < 1e-6:
        return 0.0
    return max(abs(dy * (x - x0) - dx * (y - y0)) / nm for x, y in P)


def plen(P):
    return sum(math.hypot(P[i + 1][0] - P[i][0], P[i + 1][1] - P[i][1])
               for i in range(len(P) - 1))


def main():
    rclpy.init()
    n = Node('nav_dir_probe')
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, n)
    pub = n.create_publisher(String, '/cerberus/local_command', 10)
    plans = {}
    n.create_subscription(
        Path, '/plan', lambda m: plans.__setitem__(
            'raw', [(p.pose.position.x, p.pose.position.y) for p in m.poses]), 10)

    t = time.time()
    while time.time() - t < 4:
        rclpy.spin_once(n, timeout_sec=0.05)

    for label, rel_deg in CASES:
        plans.clear()
        tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        sx = tf.transform.translation.x
        sy = tf.transform.translation.y
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        a = yaw + math.radians(rel_deg)
        gx = sx + DIST * math.cos(a)
        gy = sy + DIST * math.sin(a)
        straight = math.hypot(gx - sx, gy - sy)

        pub.publish(String(data=json.dumps({
            'msg_id': 'd%d' % int(time.time() * 1000),
            'command_type': 'nav.goto_indoor',
            'payload': {'x': gx, 'y': gy, 'frame_id': 'map'},
        })))

        traj = []
        t0 = time.time()
        ns = 0.0
        while time.time() - t0 < 60:
            rclpy.spin_once(n, timeout_sec=0.02)
            el = time.time() - t0
            if el >= ns:
                ns = el + 0.15
                try:
                    tf = buf.lookup_transform('map', 'base_footprint',
                                              rclpy.time.Time())
                    traj.append((tf.transform.translation.x,
                                 tf.transform.translation.y))
                except Exception:
                    pass

        ex, ey = traj[-1] if traj else (sx, sy)
        err = math.hypot(ex - gx, ey - gy)
        P = [(sx, sy)] + traj + [(gx, gy)]
        walked = plen(traj)
        print('--- %s ---' % label)
        print('  起点(%.2f,%.2f) 车头%.0f°  目标(%.2f,%.2f) 直线=%.2fm'
              % (sx, sy, math.degrees(yaw), gx, gy, straight))
        print('  实际走了 %.2fm (%.1f 倍直线)  最大横偏=%.2fm  到点误差=%.2fm'
              % (walked, walked / max(straight, 1e-3), dev(P), err))
        rp = plans.get('raw') or []
        if rp:
            print('  规划路径: %d 点 长=%.2fm 横偏=%.2fm'
                  % (len(rp), plen(rp), dev(rp)))
        else:
            print('  规划路径: 无')
        # 等车停稳再测下一个
        time.sleep(3)


if __name__ == '__main__':
    main()