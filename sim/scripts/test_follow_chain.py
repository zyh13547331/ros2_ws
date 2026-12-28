#!/usr/bin/env python3
"""Task 6: 跟随全链路验收（检测→跟踪→语义障碍→follow_person→底盘）。"""
import math
import os
import struct
import subprocess
import sys
import time

os.environ.setdefault('ROS_DOMAIN_ID', '0')

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from cerberus_msgs.msg import TaskStatus
from cerberus_msgs.srv import SetMode

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = os.path.join(SIM_ROOT, 'logs')
os.makedirs(LOG_DIR, exist_ok=True)
CLEANUP = os.path.join(SIM_ROOT, 'scripts', 'cleanup_sim.sh')

ARGS = [
    'use_person:=true', 'person_x:=1.6', 'person_y:=0.0', 'person_ghost:=false',
    'use_slam:=false', 'use_nav:=false', 'use_task:=true', 'task_mode:=idle',
    'follow_force_nav2:=false', 'use_vision:=true', 'use_voice_sim:=false',
    'use_cloud:=false', 'use_mock_cloud:=false', 'use_video:=false',
    'use_monitor:=false', 'use_mqtt_broker:=false', 'use_probe:=false',
    'use_chassis_driver:=false',
]

FAILS = []


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name + ((' | ' + str(detail)) if detail != '' else ''), flush=True)
    if not ok:
        FAILS.append(name)


def cleanup():
    subprocess.run(['bash', CLEANUP], capture_output=True)


def parse_cloud(msg):
    out = []
    fields = {f.name: f.offset for f in msg.fields}
    if not all(k in fields for k in ('x', 'y', 'z')):
        return out
    step = msg.point_step
    data = msg.data
    n = min(msg.width * msg.height, 20000)
    ox, oy, oz = fields['x'], fields['y'], fields['z']
    for i in range(n):
        base = i * step
        if base + max(ox, oy, oz) + 4 > len(data):
            break
        x = struct.unpack_from('<f', data, base + ox)[0]
        y = struct.unpack_from('<f', data, base + oy)[0]
        z = struct.unpack_from('<f', data, base + oz)[0]
        if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
            out.append((x, y, z))
    return out


class Probe(Node):
    def __init__(self):
        super().__init__('test_follow_chain_probe')
        self.odom = None
        self.odom_xs = []
        self.mode_states = []
        self.status = None
        self.person = None
        self.clouds = []
        self.cloud_hits = 0
        self.create_subscription(Odometry, '/odom', self._odom, 20)
        self.create_subscription(String, '/cerberus/mode/state',
                                 lambda m: self.mode_states.append(m.data), 10)
        self.create_subscription(TaskStatus, '/cerberus/task/status',
                                 lambda m: setattr(self, 'status', m), 10)
        self.create_subscription(PoseStamped, '/sim/person_pose',
                                 lambda m: setattr(self, 'person', m), 20)
        self.create_subscription(PointCloud2, '/semantic_obstacles', self._cloud, 10)
        self.cli = self.create_client(SetMode, '/cerberus/mode/set_mode')

    def _odom(self, m):
        self.odom = m
        self.odom_xs.append(m.pose.pose.position.x)

    def _cloud(self, m):
        self.clouds.append((m, time.monotonic()))
        if m.header.frame_id == 'base_footprint':
            for x, y, _z in parse_cloud(m):
                if 0.8 <= math.hypot(x, y) <= 2.5:
                    self.cloud_hits += 1
                    break

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def spin_until(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not pred():
            rclpy.spin_once(self, timeout_sec=0.03)
        return pred()

    def set_mode(self, mode):
        if not self.cli.wait_for_service(timeout_sec=5.0):
            return None
        req = SetMode.Request()
        req.mode = mode
        req.vision_enabled = True
        req.enable_classes = []
        fut = self.cli.call_async(req)
        end = time.monotonic() + 5.0
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
        return fut.result() if fut.done() else None

    def pos(self):
        p = self.odom.pose.pose.position
        return (p.x, p.y)


def main():
    cleanup()
    log_path = os.path.join(LOG_DIR, 'test_follow_chain.log')
    lf = open(log_path, 'w')
    proc = subprocess.Popen(['ros2', 'launch', 'cerberus_sim', 'full.launch.py'] + ARGS,
                            stdout=lf, stderr=subprocess.STDOUT)
    rclpy.init()
    node = Probe()
    try:
        ready = node.spin_until(
            lambda: node.odom is not None and node.person is not None
            and any('idle' in s for s in node.mode_states), 25.0)
        check('stack_ready', ready)
        if not ready:
            print('launch log tail:', open(log_path, errors='ignore').read()[-2000:])
            return 1
        node.spin_for(4.0)

        res = node.set_mode('follow')
        check('set_follow_ok', res is not None and res.success,
              '' if res is None else res.message)
        moved_state = node.spin_until(lambda: any('follow' in s for s in node.mode_states), 2.0)
        check('mode_state_follow', moved_state, node.mode_states[-3:])

        x0 = node.pos()[0]
        moved = node.spin_until(
            lambda: node.odom is not None and node.pos()[0] - x0 > 0.15
            and node.status is not None and bool(node.status.state), 20.0)
        check('robot_moves_toward_person', moved, None if node.odom is None else round(node.pos()[0] - x0, 3))
        if not moved and node.status is not None:
            print('task status:', node.status.state, node.status.message)
        check('task_status_nonempty', node.status is not None and bool(node.status.state),
              None if node.status is None else (node.status.state, node.status.message))

        # 等语义障碍点云（人方向 0.8..2.5m）
        node.spin_until(lambda: node.cloud_hits > 0 and len(node.clouds) > 0, 8.0)
        check('semantic_obstacles_cloud', len(node.clouds) >= 1, len(node.clouds))
        check('semantic_points_near_person', node.cloud_hits > 0, node.cloud_hits)

        node.spin_for(5.0)
        p = node.pos()
        person = (node.person.pose.position.x, node.person.pose.position.y)
        d = math.hypot(person[0] - p[0], person[1] - p[1])
        check('final_follow_distance', abs(d - 1.00) <= 0.35, round(d, 3))
        a = node.pos()
        node.spin_for(0.5)
        b = node.pos()
        disp = math.hypot(b[0] - a[0], b[1] - a[1])
        check('final_linear_speed_low', disp < 0.05, round(disp, 4))

        res_idle = node.set_mode('idle')
        check('set_idle_ok', res_idle is not None and res_idle.success)
        node.spin_for(1.0)
        a = node.pos()
        node.spin_for(0.5)
        b = node.pos()
        disp_idle = math.hypot(b[0] - a[0], b[1] - a[1])
        check('idle_stops', disp_idle < 0.03, round(disp_idle, 4))
        idle_status = node.spin_until(
            lambda: node.status is not None and 'idle' in node.status.state.lower(), 2.0)
        check('status_reflects_idle', idle_status,
              None if node.status is None else node.status.state)
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        try:
            proc.terminate()
            proc.wait(timeout=5)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass
        try:
            lf.close()
        except Exception:
            pass
        cleanup()
    if FAILS:
        print('RESULT: FAIL ->', ', '.join(FAILS))
        return 1
    print('RESULT: PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
