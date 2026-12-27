#!/usr/bin/env python3
"""导航「绕圈」分层诊断探针。

目的：把「绕圈」拆成三个互相独立的问题，分别量化，不再靠猜。

  1. 可达性  —— 从当前位姿到目标，NavFn 在全局代价图上能不能规划出
               一条「接近直线」的路径？如果规划出来本身就绕，问题在
               costmap/地图；如果规划是直线，问题在执行层。
  2. 命令保真 —— /cmd_vel_nav 想要的 (v,w) 与底盘真正下发的轮速之间
               差多少？抖振（dither）会不会把瞬时角速度放大。
  3. 收敛性  —— 车实际轨迹相对规划路径偏了多少、走了几倍路程。

用法（板端）：
    unset ROS_DOMAIN_ID
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash
    python3 nav_diag_probe.py [--dist 0.8] [--rel 0,90,-90,180] [--no-move]

--no-move 只规划、不动车，用来安全地检查可达性。
"""
import argparse
import json
import math
import time

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String


def plen(pts):
    return sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
               for i in range(len(pts) - 1))


def dev(pts):
    """最大横向偏离「首尾连线」。"""
    if len(pts) < 3:
        return 0.0
    x0, y0 = pts[0]
    x1, y1 = pts[-1]
    dx, dy = x1 - x0, y1 - y0
    nm = math.hypot(dx, dy)
    if nm < 1e-6:
        return 0.0
    ux, uy = dx / nm, dy / nm
    best = 0.0
    for x, y in pts:
        best = max(best, abs((x - x0) * (-uy) + (y - y0) * ux))
    return best


class Diag(Node):
    def __init__(self):
        super().__init__('nav_diag_probe')
        self.buf = tf2_ros.Buffer()
        self.lis = tf2_ros.TransformListener(self.buf, self)
        self.plans = {}
        self.cmds = []
        self.odom = []
        self.create_subscription(
            Path, '/plan', lambda m: self.plans.__setitem__('raw', [
                (p.pose.position.x, p.pose.position.y) for p in m.poses]), 5)
        self.create_subscription(
            Path, '/received_global_plan', lambda m: self.plans.__setitem__(
                'recv', [(p.pose.position.x, p.pose.position.y)
                         for p in m.poses]), 5)
        self.create_subscription(
            Path, '/local_plan', lambda m: self.plans.__setitem__('local', [
                (p.pose.position.x, p.pose.position.y) for p in m.poses]), 5)
        from geometry_msgs.msg import Twist
        self.create_subscription(
            Twist, '/cmd_vel_nav', lambda m: self.cmds.append(
                (time.time(), m.linear.x, m.angular.z)), 20)
        self.create_subscription(
            Odometry, '/odom', lambda m: self.odom.append(
                (time.time(), m.pose.pose.position.x, m.pose.pose.position.y,
                 m.twist.twist.linear.x, m.twist.twist.angular.z)), 20)
        self.nav_pub = self.create_publisher(String, '/cerberus/command', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)

    def spin_for(self, sec):
        t0 = time.time()
        while time.time() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.05)

    def pose(self):
        tf = self.buf.lookup_transform('map', 'base_footprint',
                                       rclpy.time.Time())
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return t.x, t.y, yaw

    def plan_only(self, gx, gy, yaw_deg=None):
        """直接问 planner_server 要一条路径，不动车。"""
        from nav2_msgs.action import ComputePathToPose
        from rclpy.action import ActionClient
        if not hasattr(self, '_ac'):
            self._ac = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        if not self._ac.wait_for_server(timeout_sec=10.0):
            return None
        g = PoseStamped()
        g.header.frame_id = 'map'
        g.header.stamp = self.get_clock().now().to_msg()
        g.pose.position.x = gx
        g.pose.position.y = gy
        y = math.radians(yaw_deg) if yaw_deg is not None else 0.0
        g.pose.orientation.z = math.sin(y / 2)
        g.pose.orientation.w = math.cos(y / 2)
        fut = self._ac.call_async(ComputePathToPose.Goal(goal=g, use_start=False))
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 20:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not fut.done():
            return None
        res = fut.result()
        if res is None or not res.result:
            return None
        return [(p.pose.position.x, p.pose.position.y) for p in res.result.path.poses]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dist', type=float, default=0.8)
    ap.add_argument('--rel', default='0,90,-90,180')
    ap.add_argument('--no-move', action='store_true')
    ap.add_argument('--move', default='')
    args = ap.parse_args()
    rels = [float(x) for x in args.rel.split(',') if x.strip()]
    move_rels = ([float(x) for x in args.move.split(',') if x.strip()]
                 if args.move else ([] if args.no_move else rels))

    rclpy.init()
    n = Diag()
    n.spin_for(4.0)
    sx, sy, syaw = n.pose()
    print('起点 (%.2f, %.2f) 车头 %.0f°' % (sx, sy, math.degrees(syaw)))

    print('\n===== 1) 可达性：只看规划，不动车 =====')
    print('相对角  目标            直线   规划长  倍数   规划横偏  可行?')
    results = {}
    for rel in rels:
        a = syaw + math.radians(rel)
        gx = sx + args.dist * math.cos(a)
        gy = sy + args.dist * math.sin(a)
        straight = math.hypot(gx - gx, gy - gy) or 0.0
        straight = math.hypot(args.dist * math.cos(a), args.dist * math.sin(a))
        p = n.plan_only(gx, gy)
        if p is None:
            print('%6.0f°  (%5.2f,%5.2f)  %5.2f   ——      ——     ——       否'
                  % (rel, gx, gy, straight))
            results[rel] = None
            continue
        L = plen(p)
        d = dev([(sx, sy)] + p)
        ok = '是' if L < straight * 1.35 and d < 0.35 else '绕'
        print('%6.0f°  (%5.2f,%5.2f)  %5.2f  %6.2f  %5.2f  %6.2f    %s'
              % (rel, gx, gy, straight, L, L / max(straight, 1e-3), d, ok))
        results[rel] = (L, d, p)

    if not move_rels:
        print('\n(--no-move：跳过实车行驶)')
        return

    print('\n===== 2) 命令保真 + 3) 收敛性 =====')
    for rel in move_rels:
        n.plans.clear()
        n.cmds.clear()
        sx, sy, syaw = n.pose()
        a = syaw + math.radians(rel)
        gx = sx + args.dist * math.cos(a)
        gy = sy + args.dist * math.sin(a)
        straight = args.dist
        n.nav_pub.publish(String(data=json.dumps({
            'msg_id': 'dg%d' % int(time.time() * 1000),
            'command_type': 'nav.goto_indoor',
            'payload': {'x': gx, 'y': gy, 'frame_id': 'map'},
        })))
        traj = []
        t0 = time.time()
        nxt = 0.0
        while time.time() - t0 < 50:
            rclpy.spin_once(n, timeout_sec=0.02)
            el = time.time() - t0
            if el >= nxt:
                nxt = el + 0.15
                try:
                    px, py, _ = n.pose()
                    traj.append((px, py))
                except Exception:
                    pass
        ex, ey = traj[-1] if traj else (sx, sy)
        err = math.hypot(ex - gx, ey - gy)
        walked = plen(traj)

        # 命令统计
        w = [c[2] for c in n.cmds]
        v = [c[1] for c in n.cmds]
        stats = ''
        if w:
            ws = sorted(abs(x) for x in w if abs(x) > 1e-4)
            vs = sorted(abs(x) for x in v if abs(x) > 1e-4)
            stats = ('  /cmd_vel_nav %d 帧 (%.1fHz)  |w| 中位 %.2f 最大 %.2f'
                     '  |v| 中位 %.2f 最大 %.2f'
                     % (len(w), len(w) / 50.0,
                        ws[len(ws) // 2] if ws else 0, max(ws) if ws else 0,
                        vs[len(vs) // 2] if vs else 0, max(vs) if vs else 0))

        rp = n.plans.get('raw') or []
        print('--- 相对 %+.0f° ---' % rel)
        print('  目标(%.2f,%.2f) 直线 %.2fm' % (gx, gy, straight))
        print('  实际走了 %.2fm (%.1f 倍)  最大横偏 %.2fm  到点误差 %.2fm'
              % (walked, walked / max(straight, 1e-3),
                 dev([(sx, sy)] + traj + [(gx, gy)]), err))
        if rp:
            print('  规划路径 %d 点 长 %.2fm 横偏 %.2fm (%.1f 倍直线)'
                  % (len(rp), plen(rp), dev([(sx, sy)] + rp),
                     plen(rp) / max(straight, 1e-3)))
        else:
            print('  规划路径：无')
        if stats:
            print(stats)
        time.sleep(3)

    n.destroy_node()


if __name__ == '__main__':
    main()