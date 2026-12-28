#!/usr/bin/env python3
"""Task 2: sim_camera_bridge 话题对齐、深度 16UC1 编码、光学 TF。

用法：
  ROS_DOMAIN_ID=0 /usr/bin/python3 sim/scripts/test_camera_bridge.py
"""
import math
import os
import subprocess
import sys
import time

os.environ.setdefault('ROS_DOMAIN_ID', '0')

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data, DurabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from tf2_msgs.msg import TFMessage

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = os.path.join(SIM_ROOT, 'logs')
os.makedirs(LOG_DIR, exist_ok=True)
CLEANUP = os.path.join(SIM_ROOT, 'scripts', 'cleanup_sim.sh')


def cleanup():
    if os.path.exists(CLEANUP):
        subprocess.run(['bash', CLEANUP], capture_output=True)


class Probe(Node):
    def __init__(self):
        super().__init__('test_camera_bridge')
        self.rgb = []
        self.depth = []
        self.info = []
        self.tf_static = None
        self.create_subscription(Image, '/camera/color/image_raw', lambda m: self.rgb.append(m),
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth/image_raw', lambda m: self.depth.append(m),
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', lambda m: self.info.append(m), 10)
        qos_latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TFMessage, '/tf_static', self._on_tf, qos_latched)

    def _on_tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'camera_link' and t.child_frame_id == 'camera_optical_frame':
                self.tf_static = t
                return


FAILS = []


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name + ((' | ' + str(detail)) if detail != '' else ''), flush=True)
    if not ok:
        FAILS.append(name)


def quat_rotate_vec(x, y, z, w, v):
    vx, vy, vz = v
    # v' = v + 2*w*(q x v) + 2*(q x (q x v))
    cx = y * vz - z * vy
    cy = z * vx - x * vz
    cz = x * vy - y * vx
    ccx = y * cz - z * cy
    ccy = z * cx - x * cz
    ccz = x * cy - y * cx
    return (vx + 2 * w * cx + 2 * ccx,
            vy + 2 * w * cy + 2 * ccy,
            vz + 2 * w * cz + 2 * ccz)


def unit_tests():
    try:
        from cerberus_sim.scripts.sim_camera_bridge import depth_to_mm16
    except Exception as exc:
        check('import_depth_to_mm16', False, repr(exc))
        return
    check('import_depth_to_mm16', True)
    arr = np.array([[np.nan, np.inf, -np.inf, -1.0],
                    [0.0, 0.001, 1.5, 100.0]], dtype=np.float32)
    out = depth_to_mm16(arr)
    got = out.astype(np.int64).reshape(-1).tolist()
    exp = [0, 0, 0, 0, 0, 1, 1500, 65535]
    check('depth_to_mm16_edges', out.dtype == np.uint16 and got == exp, (str(out.dtype), got))


def integration():
    cleanup()
    robot_log = os.path.join(LOG_DIR, 'camera_bridge_robot.log')
    bridge_log = os.path.join(LOG_DIR, 'camera_bridge_test.log')
    lf1 = open(robot_log, 'w')
    lf2 = open(bridge_log, 'w')
    p_robot = subprocess.Popen(['ros2', 'launch', 'cerberus_sim', 'robot.launch.py'],
                               stdout=lf1, stderr=subprocess.STDOUT)
    p_bridge = subprocess.Popen(['ros2', 'run', 'cerberus_sim', 'sim_camera_bridge'],
                                stdout=lf2, stderr=subprocess.STDOUT)
    node = Probe()
    try:
        def spin_until(cond, timeout):
            t0 = time.monotonic()
            while not cond() and time.monotonic() - t0 < timeout:
                rclpy.spin_once(node, timeout_sec=0.05)
            return cond()

        spin_until(lambda: len(node.rgb) >= 5 and len(node.depth) >= 5 and len(node.info) >= 5
                   and node.tf_static is not None, 30.0)
        check('rgb_frames', len(node.rgb) >= 5, len(node.rgb))
        check('depth_frames', len(node.depth) >= 5, len(node.depth))
        check('info_frames', len(node.info) >= 5, len(node.info))
        if node.rgb:
            im = node.rgb[-1]
            check('rgb_encoding_size', im.width == 320 and im.height == 240 and im.encoding == 'rgb8'
                  and len(im.data) == 320 * 240 * 3, (im.width, im.height, im.encoding, len(im.data)))
            check('rgb_frame', im.header.frame_id == 'camera_optical_frame', im.header.frame_id)
        if node.info:
            ci = node.info[-1]
            check('info_k', ci.width == 320 and ci.k[0] > 0, (ci.width, ci.k[0]))
            check('info_frame', ci.header.frame_id == 'camera_optical_frame', ci.header.frame_id)
        if node.depth:
            dep = node.depth[-1]
            check('depth_encoding', dep.encoding == '16UC1' and dep.step == dep.width * 2
                  and dep.is_bigendian == 0,
                  (dep.encoding, dep.step, dep.width, dep.is_bigendian))
            check('depth_frame', dep.header.frame_id == 'camera_optical_frame', dep.header.frame_id)
            if dep.encoding == '16UC1' and len(dep.data) == dep.height * dep.width * 2:
                a = np.frombuffer(dep.data, dtype='<u2').reshape(dep.height, dep.width)
                valid = ((a >= 100) & (a <= 8000)).mean()
                check('depth_valid_ratio', valid >= 0.10, round(float(valid), 3))
            else:
                check('depth_valid_ratio', False, 'bad data len')
        if node.tf_static is not None:
            r = node.tf_static.transform.rotation
            q = (r.x, r.y, r.z, r.w)
            z_axis = quat_rotate_vec(*q, (0.0, 0.0, 1.0))
            err = math.sqrt((z_axis[0] - 1.0) ** 2 + z_axis[1] ** 2 + z_axis[2] ** 2)
            check('optical_axis_in_link', err < 0.05, (tuple(round(v, 4) for v in z_axis), round(err, 4)))
        else:
            check('optical_axis_in_link', False, 'no static tf')
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        for p, f in ((p_bridge, lf2), (p_robot, lf1)):
            try:
                p.terminate()
                p.wait(timeout=5)
            except Exception:
                try:
                    p.kill()
                except Exception:
                    pass
            try:
                f.close()
            except Exception:
                pass
        cleanup()


def main():
    unit_tests()
    rclpy.init()
    try:
        integration()
    except Exception as exc:
        check('integration_exception', False, repr(exc))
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
