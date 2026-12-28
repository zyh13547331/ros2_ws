#!/usr/bin/env python3
"""Task 3: full.launch.py 骨架 + 任务模式切换 + cmd_vel 转发链路。"""
import os
import subprocess
import sys
import time

os.environ.setdefault('ROS_DOMAIN_ID', '0')

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from cerberus_msgs.msg import TaskStatus
from cerberus_msgs.srv import SetMode

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = os.path.join(SIM_ROOT, 'logs')
os.makedirs(LOG_DIR, exist_ok=True)
CLEANUP = os.path.join(SIM_ROOT, 'scripts', 'cleanup_sim.sh')

BASE_ARGS = [
    'use_slam:=false', 'use_nav:=false', 'use_vision:=false', 'use_person:=false',
    'use_voice_sim:=false', 'use_cloud:=false', 'use_mock_cloud:=false',
    'use_video:=false', 'use_monitor:=false', 'use_mqtt_broker:=false',
    'use_probe:=false', 'use_chassis_driver:=false',
]


def cleanup():
    if os.path.exists(CLEANUP):
        subprocess.run(['bash', CLEANUP], capture_output=True)


FAILS = []


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name + ((' | ' + str(detail)) if detail != '' else ''), flush=True)
    if not ok:
        FAILS.append(name)


class Probe(Node):
    def __init__(self):
        super().__init__('test_full_task_smoke')
        self.mode_states = []
        self.odom_x = []
        self.task_status = 0
        self.create_subscription(String, '/cerberus/mode/state', lambda m: self.mode_states.append(m.data), 10)
        self.create_subscription(Odometry, '/odom', lambda m: self.odom_x.append(m.pose.pose.position.x), 20)
        self.create_subscription(TaskStatus, '/cerberus/task/status', lambda m: setattr(self, 'task_status', self.task_status + 1), 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.set_cli = self.create_client(SetMode, '/cerberus/mode/set_mode')
        self.get_cli = self.create_client(Trigger, '/cerberus/mode/get_mode')

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def call(self, cli, req, timeout=5.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        fut = cli.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
        return fut.result() if fut.done() else None

    def set_mode(self, mode):
        req = SetMode.Request()
        req.mode = mode
        req.vision_enabled = False
        req.enable_classes = []
        return self.call(self.set_cli, req)

    def drive(self, vx, seconds, hz=10.0):
        period = 1.0 / hz
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            m = Twist()
            m.linear.x = vx
            self.cmd_pub.publish(m)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(period)
        self.cmd_pub.publish(Twist())
        rclpy.spin_once(self, timeout_sec=0.0)


def start_launch(extra_args, log_name):
    log_path = os.path.join(LOG_DIR, log_name)
    lf = open(log_path, 'w')
    proc = subprocess.Popen(['ros2', 'launch', 'cerberus_sim', 'full.launch.py'] + extra_args,
                            stdout=lf, stderr=subprocess.STDOUT)
    return proc, lf, log_path


def stop_launch(proc, lf):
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


def case_task_layer():
    cleanup()
    proc, lf, log_path = start_launch(BASE_ARGS, 'full_task_smoke.log')
    node = Probe()
    try:
        t0 = time.monotonic()
        while len(node.mode_states) == 0 and time.monotonic() - t0 < 25.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        check('mode_state_initial', any('idle' in s for s in node.mode_states), node.mode_states[-1:] )
        services = dict(node.get_service_names_and_types())
        check('set_mode_service', '/cerberus/mode/set_mode' in services)
        check('get_mode_service', '/cerberus/mode/get_mode' in services)
        node.spin_for(1.0)
        check('task_status_publisher', node.task_status > 0, node.task_status)

        res = node.set_mode('waypoint')
        check('set_waypoint_ok', res is not None and res.success, '' if res is None else res.message)
        t0 = time.monotonic()
        while not any('waypoint' in s for s in node.mode_states) and time.monotonic() - t0 < 1.5:
            rclpy.spin_once(node, timeout_sec=0.05)
        check('state_waypoint', any('waypoint' in s for s in node.mode_states), node.mode_states[-1:])

        t0 = time.monotonic()
        while len(node.odom_x) < 3 and time.monotonic() - t0 < 15.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        check('task_odom_available', len(node.odom_x) >= 3, len(node.odom_x))
        if not node.odom_x:
            print('launch log tail:', open(log_path, errors='ignore').read()[-1500:])
            return
        node.spin_for(0.8)
        x0 = node.odom_x[-1]
        node.drive(0.15, 1.5)
        node.spin_for(0.4)
        dx = node.odom_x[-1] - x0
        check('waypoint_cmd_forwarded', dx > 0.10, round(dx, 4))

        res = node.set_mode('idle')
        check('set_idle_ok', res is not None and res.success)
        node.spin_for(0.8)
        x0 = node.odom_x[-1]
        node.drive(0.15, 1.0)
        node.spin_for(0.4)
        dx2 = node.odom_x[-1] - x0
        check('idle_blocks_cmd_vel', dx2 < 0.03, round(dx2, 4))
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        stop_launch(proc, lf)


def case_no_task():
    proc, lf, log_path = start_launch(BASE_ARGS + ['use_task:=false'], 'full_task_smoke_no_task.log')
    node = Probe()
    try:
        t0 = time.monotonic()
        while len(node.odom_x) < 3 and time.monotonic() - t0 < 25.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        check('no_task_odom', len(node.odom_x) > 0, len(node.odom_x))
        node.spin_for(0.5)
        x0 = node.odom_x[-1]
        node.drive(0.15, 1.5)
        node.spin_for(0.4)
        dx = node.odom_x[-1] - x0
        check('no_task_cmd_vel_direct', dx > 0.10, round(dx, 4))
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        stop_launch(proc, lf)


def main():
    rclpy.init()
    try:
        case_task_layer()
    except Exception as exc:
        check('case_task_layer_exception', False, repr(exc))
        cleanup()
    try:
        case_no_task()
    except Exception as exc:
        check('case_no_task_exception', False, repr(exc))
        cleanup()
    finally:
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
    if FAILS:
        print('RESULT: FAIL ->', ', '.join(FAILS))
        return 1
    print('RESULT: PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
