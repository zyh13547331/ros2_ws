#!/usr/bin/env python3
"""Task 1: robot.launch.py 参数化（odom_topic / cmd_vel_topic / enable_imu / use_odom_tf）。

用法（已 source ROS 与 build/native、build/sim）：
  ROS_DOMAIN_ID=0 /usr/bin/python3 sim/scripts/test_robot_launch_args.py
"""
import math
import os
import subprocess
import sys
import time

os.environ.setdefault('ROS_DOMAIN_ID', '0')

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = os.path.join(SIM_ROOT, 'logs')
os.makedirs(LOG_DIR, exist_ok=True)
CLEANUP = os.path.join(SIM_ROOT, 'scripts', 'cleanup_sim.sh')


def cleanup():
    if os.path.exists(CLEANUP):
        subprocess.run(['bash', CLEANUP], capture_output=True)


class Probe(Node):
    def __init__(self, tag):
        super().__init__('test_robot_launch_args_' + tag)
        self.odom_gt = []
        self.odom = []
        self.imu = 0
        self.tf_odom_base = False
        self.create_subscription(Odometry, '/ground_truth/odom',
                                 lambda m: self.odom_gt.append(m.pose.pose.position.x), 20)
        self.create_subscription(Odometry, '/odom',
                                 lambda m: self.odom.append(m.pose.pose.position.x), 20)
        self.create_subscription(Imu, '/imu', self._on_imu, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/tf', self._on_tf, 20)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_sim = self.create_publisher(Twist, '/cmd_vel_sim', 10)

    def _on_imu(self, _m):
        self.imu += 1

    def _on_tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'odom' and t.child_frame_id == 'base_footprint':
                self.tf_odom_base = True

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def drive(self, pub, vx, seconds, hz=10.0):
        period = 1.0 / hz
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            msg = Twist()
            msg.linear.x = vx
            pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(period)
        msg = Twist()
        pub.publish(msg)
        rclpy.spin_once(self, timeout_sec=0.0)


def start_launch(extra_args, log_name):
    log_path = os.path.join(LOG_DIR, log_name)
    log = open(log_path, 'w')
    cmd = ['ros2', 'launch', 'cerberus_sim', 'robot.launch.py'] + extra_args
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
    return proc, log, log_path


def stop_launch(proc, log):
    try:
        proc.terminate()
        proc.wait(timeout=5)
    except Exception:
        try:
            proc.kill()
        except Exception:
            pass
    try:
        log.close()
    except Exception:
        pass
    cleanup()


FAILS = []


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name + ((' | ' + str(detail)) if detail != '' else ''), flush=True)
    if not ok:
        FAILS.append(name)


def case_parameterized():
    cleanup()
    proc, log, log_path = start_launch([
        'odom_topic:=/ground_truth/odom',
        'use_odom_tf:=false',
        'cmd_vel_topic:=cmd_vel_sim',
        'enable_imu:=false',
    ], 'test_robot_launch_args_param.log')
    node = Probe('param')
    try:
        t0 = time.monotonic()
        while not node.odom_gt and time.monotonic() - t0 < 25.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        check('ground_truth_odom_arrives', len(node.odom_gt) > 0, len(node.odom_gt))
        if not node.odom_gt:
            print('launch log tail:', open(log_path, errors='ignore').read()[-1500:])
            return
        # 3s window: /odom, /imu, odom->base_footprint TF must all be absent
        node.odom.clear()
        node.imu = 0
        # tf flag may have been set before? reset
        node.tf_odom_base = False
        node.spin_for(3.0)
        check('odom_absent', len(node.odom) == 0, len(node.odom))
        check('imu_absent', node.imu == 0, node.imu)
        check('tf_odom_base_absent', not node.tf_odom_base)

        # services
        services = dict(node.get_service_names_and_types())
        check('get_entity_state_service', '/get_entity_state' in services)
        check('set_entity_state_service', '/set_entity_state' in services)

        # /cmd_vel must NOT move the robot
        x0 = node.odom_gt[-1]
        node.drive(node.pub_cmd, 0.2, 1.0)
        node.spin_for(0.4)
        x1 = node.odom_gt[-1]
        check('cmd_vel_not_driving', abs(x1 - x0) < 0.05, round(x1 - x0, 4))

        # /cmd_vel_sim drives
        x0 = node.odom_gt[-1]
        node.drive(node.pub_sim, 0.2, 1.5)
        node.spin_for(0.5)
        x1 = node.odom_gt[-1]
        check('cmd_vel_sim_drives', (x1 - x0) > 0.15, round(x1 - x0, 4))
    finally:
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
        stop_launch(proc, log)


def case_default():
    proc, log, log_path = start_launch([], 'test_robot_launch_args_default.log')
    node = Probe('default')
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 25.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.odom and node.imu > 0 and node.tf_odom_base:
                break
        check('default_odom', len(node.odom) > 0, len(node.odom))
        check('default_imu', node.imu > 0, node.imu)
        check('default_tf_odom_base', node.tf_odom_base)
    finally:
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
        stop_launch(proc, log)


def main():
    rclpy.init()
    try:
        case_parameterized()
        if rclpy.ok():
            rclpy.shutdown()
    except Exception as exc:
        check('case_parameterized_exception', False, repr(exc))
        cleanup()
    try:
        rclpy.init()
        case_default()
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
