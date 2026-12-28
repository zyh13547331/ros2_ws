#!/usr/bin/env python3
"""sim/scripts/sim_smoke.py —— 仿真冒烟测试：起最小链路，检查关键话题/TF 有数据

启动 robot.launch.py（gzserver + spawn + robot_state_publisher + odom_tf，
不启 Nav2），输出子进程日志到 logs/smoke_launch.log，然后检查：
  - /odom /scan /imu 有数据，odom->base_footprint TF 存在
  - /odom 位姿会随 cmd_vel 真实变化（车真能动，且 odom 是真位姿）
判定通过返回 0，否则 1。

注意：
  - 启动前必须先清理旧的 gzserver / ros2 launch / ros2 topic pub，
    否则端口被占 gzserver 直接 exit 255，或旧 cmd_vel 把车开跑。
  - gazebo_ros_diff_drive 没有 cmd_vel 超时：发完测试速度要再发一条 0 停住。

用法：
  source /opt/ros/humble/setup.bash
  source build/native/install/setup.bash
  source build/sim/install/setup.bash
  python3 sim/scripts/sim_smoke.py
"""

import os
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Imu
from geometry_msgs.msg import Twist
from tf2_msgs.msg import TFMessage

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = os.path.join(SIM_ROOT, 'logs')
os.makedirs(LOG_DIR, exist_ok=True)
LAUNCH_LOG = os.path.join(LOG_DIR, 'smoke_launch.log')


def kill_stale():
    cleanup = os.path.join(SIM_ROOT, 'scripts', 'cleanup_sim.sh')
    if os.path.exists(cleanup):
        subprocess.run(['bash', cleanup], capture_output=True)
    else:
        subprocess.run(['pkill', '-f', 'ros2 launch cerberus_sim'],
                       capture_output=True)
        subprocess.run(['pkill', '-x', 'gzserver'], capture_output=True)
        time.sleep(1.0)
        subprocess.run(['pkill', '-9', '-x', 'gzserver'], capture_output=True)
        time.sleep(1.0)


class Smoke(Node):
    def __init__(self):
        super().__init__('sim_smoke')
        self.got = {'odom': False, 'scan': False, 'imu': False, 'tf': False}
        self.tf_odom_base = False
        self.odom = []   # (x, y)
        self.create_subscription(Odometry, 'odom', self._odom, 10)
        self.create_subscription(LaserScan, 'scan', self._scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Imu, 'imu', self._imu,
                                 qos_profile_sensor_data)
        self.create_subscription(TFMessage, 'tf', self._tf, 10)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)

    def _odom(self, m):
        self.got['odom'] = True
        p = m.pose.pose.position
        self.odom.append((p.x, p.y))

    def _scan(self, m):
        self.got['scan'] = True

    def _imu(self, m):
        self.got['imu'] = True

    def _tf(self, m):
        for t in m.transforms:
            if (t.header.frame_id == 'odom'
                    and t.child_frame_id == 'base_footprint'):
                self.tf_odom_base = True
                self.got['tf'] = True


def spin_for(node, sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def drive(node, vx, duration):
    """持续发 vx 一段时间，最后再发零速让 diff_drive 停下（它无超时）。"""
    t0 = time.time()
    while time.time() - t0 < duration:
        msg = Twist()
        msg.linear.x = vx
        node.pub.publish(msg)
        spin_for(node, 0.05)
    for _ in range(5):
        node.pub.publish(Twist())
        spin_for(node, 0.05)


def main():
    kill_stale()
    logf = open(LAUNCH_LOG, 'w')
    proc = subprocess.Popen(
        ['ros2', 'launch', 'cerberus_sim', 'robot.launch.py'],
        stdout=logf, stderr=subprocess.STDOUT)
    rclpy.init()
    node = Smoke()
    try:
        spin_for(node, 12.0)
        ok_topics = (all(node.got.values()) and node.tf_odom_base
                     and len(node.odom) > 5)
        print('[smoke] topics:', node.got, 'tf_odom_base:',
              node.tf_odom_base, 'odom_msgs:', len(node.odom))
        if not ok_topics:
            print('[smoke] FAIL (topics) see', LAUNCH_LOG)
            return 1

        x0, y0 = node.odom[-1]
        drive(node, 0.20, 2.0)
        spin_for(node, 0.3)
        x1, y1 = node.odom[-1]
        moved = ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5
        print(f'[smoke] pose ({x0:.3f},{y0:.3f}) -> ({x1:.3f},{y1:.3f}), '
              f'moved={moved:.3f}m')
        ok = moved > 0.15
        print('[smoke]', 'PASS' if ok else 'FAIL',
              '(subprocess log:', LAUNCH_LOG, ')')
        return 0 if ok else 1
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()
        logf.close()
        kill_stale()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    sys.exit(main())
