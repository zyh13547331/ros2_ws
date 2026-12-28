#!/usr/bin/env python3
"""Task 5: 动态 person 模型 + sim_target_driver + sim_detector + 真实 ByteTrack。"""
import math
import os
import subprocess
import sys
import time

os.environ.setdefault('ROS_DOMAIN_ID', '0')

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from cerberus_msgs.msg import DetectionArray

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = os.path.join(SIM_ROOT, 'logs')
os.makedirs(LOG_DIR, exist_ok=True)
CLEANUP = os.path.join(SIM_ROOT, 'scripts', 'cleanup_sim.sh')

ARGS = [
    'use_person:=true', 'person_x:=1.5', 'person_y:=0.0', 'person_ghost:=false',
    'use_slam:=false', 'use_nav:=false', 'use_task:=false', 'use_vision:=true',
    'use_voice_sim:=false', 'use_cloud:=false', 'use_mock_cloud:=false',
    'use_video:=false', 'use_monitor:=false', 'use_mqtt_broker:=false',
    'use_probe:=false', 'use_chassis_driver:=false',
]

FAILS = []


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name + ((' | ' + str(detail)) if detail != '' else ''), flush=True)
    if not ok:
        FAILS.append(name)


def cleanup():
    subprocess.run(['bash', CLEANUP], capture_output=True)


class Probe(Node):
    def __init__(self):
        super().__init__('test_detector_probe')
        self.detections = []   # (msg, recv_mono)
        self.tracks = []
        self.person_pose = None
        self.create_subscription(DetectionArray, '/cerberus/detections',
                                 lambda m: self.detections.append((m, time.monotonic())), 20)
        self.create_subscription(DetectionArray, '/cerberus/tracks',
                                 lambda m: self.tracks.append((m, time.monotonic())), 20)
        self.create_subscription(PoseStamped, '/sim/person_pose',
                                 lambda m: setattr(self, 'person_pose', m), 20)
        self.pub_target = self.create_publisher(PoseStamped, '/sim/target_cmd', 10)

    def send_target(self, x, y):
        m = PoseStamped()
        m.header.frame_id = 'odom'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x = x
        m.pose.position.y = y
        m.pose.orientation.w = 1.0
        self.pub_target.publish(m)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def spin_until(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not pred():
            rclpy.spin_once(self, timeout_sec=0.03)
        return pred()


def latest_person_det(node):
    for m, _ in reversed(node.detections):
        if len(m.detections) > 0:
            return m
    return None


def main():
    sdf_coll = os.path.join(SIM_ROOT, 'models', 'person_sim', 'model.sdf')
    sdf_ghost = os.path.join(SIM_ROOT, 'models', 'person_ghost', 'model.sdf')
    check('person_sim_sdf_has_collision',
          os.path.isfile(sdf_coll) and '<collision' in open(sdf_coll).read())
    check('person_ghost_sdf_no_collision',
          os.path.isfile(sdf_ghost) and '<collision' not in open(sdf_ghost).read())
    if FAILS:
        print('RESULT: FAIL ->', ', '.join(FAILS))
        return 1

    cleanup()
    log_path = os.path.join(LOG_DIR, 'test_detector.log')
    lf = open(log_path, 'w')
    proc = subprocess.Popen(['ros2', 'launch', 'cerberus_sim', 'full.launch.py'] + ARGS,
                            stdout=lf, stderr=subprocess.STDOUT)
    rclpy.init()
    node = Probe()
    try:
        ok = node.spin_until(
            lambda: len([1 for m, _ in node.tracks if len(m.detections) >= 1]) >= 3, 25.0)
        trk_frames = len([1 for m, _ in node.tracks if len(m.detections) >= 1])
        check('tracks_nonempty_frames', ok and trk_frames >= 3, trk_frames)
        if not ok:
            print('launch log tail:', open(log_path, errors='ignore').read()[-2000:])
            return 1
        dm = latest_person_det(node)
        check('detections_nonempty', dm is not None and len(dm.detections) >= 1)
        if dm:
            d = dm.detections[0]
            check('det_class', d.class_name == 'person' and d.class_id == 0, (d.class_name, d.class_id))
            check('det_conf', abs(d.confidence - 0.9) < 0.05, d.confidence)
            check('det_bounds', 0 <= d.x_min < d.x_max <= 320 and 0 <= d.y_min < d.y_max <= 240,
                  (d.x_min, d.y_min, d.x_max, d.y_max))
            cx = 0.5 * (d.x_min + d.x_max)
            h = d.y_max - d.y_min
            check('det_center_height', abs(cx - 160) <= 35 and 60 <= h <= 240, (round(cx, 1), round(h, 1)))
            check('det_frame', dm.header.frame_id == 'camera_optical_frame', dm.header.frame_id)
            cx_before = cx
        else:
            cx_before = 160.0

        node.send_target(1.0, 0.8)
        reached = node.spin_until(
            lambda: node.person_pose is not None
            and abs(node.person_pose.pose.position.x - 1.0) < 0.08
            and abs(node.person_pose.pose.position.y - 0.8) < 0.08, 12.0)
        check('person_reaches_target', reached,
              None if node.person_pose is None else
              (round(node.person_pose.pose.position.x, 2), round(node.person_pose.pose.position.y, 2)))
        node.spin_for(0.8)
        dm2 = latest_person_det(node)
        check('det_after_move_exists', dm2 is not None)
        if dm2:
            d2 = dm2.detections[0]
            cx2 = 0.5 * (d2.x_min + d2.x_max)
            check('bbox_moved_left', cx_before - cx2 > 20.0, (round(cx_before, 1), round(cx2, 1)))
        if node.person_pose is not None:
            py = node.person_pose.pose.position.y
            check('person_pose_y', abs(py - 0.8) < 0.1, round(py, 3))

        recent = node.detections[-1][1]
        node.send_target(-1.5, 0.0)
        empty_ok = node.spin_until(
            lambda: node.detections and node.detections[-1][1] > recent + 1.0
            and len(node.detections[-1][0].detections) == 0, 14.0)
        check('detections_empty_when_offscreen_or_behind', empty_ok,
              None if not node.detections else len(node.detections[-1][0].detections))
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
