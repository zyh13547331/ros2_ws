#!/usr/bin/env python3
"""Task 14: 真实 chassis_driver + 虚拟固件 + Gazebo 闭环验收。

四个子用例顺序执行，各自独立 launch/cleanup：
  A ideal 闭环（遥测/TF/控制/位移/estop 锁存与恢复）
  B physical 死区（driver_compensation false vs true）
  C physical 里程计比例误差（odom_scale=1.04）
  D ideal 堵转（真实位移但 /odom 不涨）
结果写到 sim/logs/chassis_closed_loop_result.json。
"""
import json
import math
import os
import signal
import subprocess
import sys
import time

os.environ.setdefault('ROS_DOMAIN_ID', '0')

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, BatteryState, Range
from diagnostic_msgs.msg import DiagnosticArray
from std_srvs.srv import SetBool
from gazebo_msgs.srv import GetEntityState
from cerberus_msgs.srv import SetMode
import tf2_ros

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = os.path.join(SIM_ROOT, 'logs')
os.makedirs(LOG_DIR, exist_ok=True)
CLEANUP = os.path.join(SIM_ROOT, 'scripts', 'cleanup_sim.sh')

BASE_ARGS = [
    'use_chassis_driver:=true',
    # 该用例验证真实底盘轮式里程计链路，显式选回 wheel（/odom 来自 chassis_driver）
    'odom_source:=wheel',
    'use_slam:=false', 'use_nav:=false', 'use_task:=true', 'task_mode:=idle',
    'follow_force_nav2:=false',
    'use_vision:=false', 'use_person:=false', 'use_voice_sim:=false',
    'use_cloud:=false', 'use_mock_cloud:=false', 'use_video:=false',
    'use_monitor:=false', 'use_mqtt_broker:=false', 'use_probe:=false',
]

FAILS = []
RESULTS = {}


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name + ((' | ' + str(detail)) if detail != '' else ''), flush=True)
    if not ok:
        FAILS.append(name)
    return bool(ok)


def cleanup():
    subprocess.run(['bash', CLEANUP], capture_output=True)


class Probe(Node):
    def __init__(self):
        super().__init__('test_chassis_closed_loop_probe')
        self.odom = None
        self.gt = None
        self.odom_ts = []
        self.gt_ts = []
        self.imu_ts = []
        self.us_seen = set()
        self.battery_seen = False
        self.diag_seen = False
        self.create_subscription(Odometry, '/odom', self._odom, 50)
        self.create_subscription(Odometry, '/ground_truth/odom', self._gt, 50)
        self.create_subscription(Imu, '/imu', self._imu, 50)
        for side in ('left', 'center', 'right'):
            self.create_subscription(Range, f'/ultrasonic/{side}',
                                     lambda m, s=side: self.us_seen.add(s), 20)
        self.create_subscription(BatteryState, '/battery_state',
                                 lambda m: setattr(self, 'battery_seen', True), 10)
        self.create_subscription(DiagnosticArray, '/diagnostics',
                                 lambda m: setattr(self, 'diag_seen', True), 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.mode_cli = self.create_client(SetMode, '/cerberus/mode/set_mode')
        self.estop_cli = self.create_client(SetBool, '/chassis/estop')
        self.entity_cli = self.create_client(GetEntityState, '/get_entity_state')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def _odom(self, m):
        self.odom = m
        self.odom_ts.append(time.monotonic())

    def _gt(self, m):
        self.gt = m
        self.gt_ts.append(time.monotonic())

    def _imu(self, m):
        self.imu_ts.append(time.monotonic())

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def spin_until(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not pred():
            rclpy.spin_once(self, timeout_sec=0.02)
        return pred()

    def call(self, cli, req, timeout=5.0):
        if not self.spin_until(cli.service_is_ready, timeout):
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
        return self.call(self.mode_cli, req, 5.0)

    def set_estop(self, data):
        req = SetBool.Request()
        req.data = bool(data)
        return self.call(self.estop_cli, req, 5.0)

    def odom_x(self):
        return None if self.odom is None else self.odom.pose.pose.position.x

    def gt_x(self):
        return None if self.gt is None else self.gt.pose.pose.position.x

    def tf_ok(self, timeout=5.0):
        end = time.monotonic() + timeout
        last_err = ''
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                tr = self.tf_buffer.lookup_transform('odom', 'base_footprint',
                                                     rclpy.time.Time())
                if tr is not None:
                    return True, ''
            except Exception as exc:
                last_err = repr(exc)
        return False, last_err

    @staticmethod
    def _yaw_of(msg):
        q = msg.pose.pose.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def odom_yaw(self):
        return None if self.odom is None else self._yaw_of(self.odom)

    def gt_yaw(self):
        return None if self.gt is None else self._yaw_of(self.gt)

    def drive(self, v, duration, rate=10.0, w=0.0):
        tw = Twist()
        tw.linear.x = float(v)
        tw.angular.z = float(w)
        t0 = time.monotonic()
        end = t0 + duration
        nxt = t0
        while time.monotonic() < end:
            self.cmd_pub.publish(tw)
            rclpy.spin_once(self, timeout_sec=0.01)
            nxt += 1.0 / rate
            dt = nxt - time.monotonic()
            if dt > 0:
                time.sleep(dt)
        stop = Twist()
        for _ in range(4):
            self.cmd_pub.publish(stop)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.05)
        self.spin_for(0.5)


def run_case(name, extra_args, body):
    cleanup()
    log_path = os.path.join(LOG_DIR, f'test_chassis_{name}.log')
    lf = open(log_path, 'w')
    proc = subprocess.Popen(
        ['ros2', 'launch', 'cerberus_sim', 'full.launch.py'] + BASE_ARGS + extra_args,
        stdout=lf, stderr=subprocess.STDOUT, start_new_session=True)
    node = Probe()
    ok = False
    metrics = {}
    try:
        ready = node.spin_until(
            lambda: node.mode_cli.service_is_ready()
            and node.estop_cli.service_is_ready()
            and node.odom is not None and node.gt is not None,
            35.0)
        check(f'{name}_nodes_ready', ready,
              {'mode_srv': node.mode_cli.service_is_ready(),
               'estop_srv': node.estop_cli.service_is_ready(),
               'odom': node.odom is not None, 'gt': node.gt is not None})
        if ready:
            body(node, metrics)
            ok = True
        else:
            tail = open(log_path, errors='ignore').read()[-2500:]
            print(f'[{name}] launch log tail:\n{tail}', flush=True)
    finally:
        RESULTS[name] = metrics
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        except Exception:
            try:
                proc.terminate()
            except Exception:
                pass
        try:
            proc.wait(timeout=5)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        try:
            lf.close()
        except Exception:
            pass
        cleanup()
    return ok


def case_a(node, metrics):
    # 遥测频率（2s 窗口）
    for lst in (node.odom_ts, node.gt_ts, node.imu_ts):
        lst.clear()
    node.spin_for(2.0)
    odom_hz = len(node.odom_ts) / 2.0
    gt_hz = len(node.gt_ts) / 2.0
    imu_hz = len(node.imu_ts) / 2.0
    metrics['rates'] = {'odom': odom_hz, 'gt': gt_hz, 'imu': imu_hz}
    check('A_odom_hz_ge_5', odom_hz >= 5.0, odom_hz)
    check('A_imu_hz_ge_5', imu_hz >= 5.0, imu_hz)
    check('A_gt_hz_ge_5', gt_hz >= 5.0, gt_hz)

    all_us = node.spin_until(lambda: node.us_seen == {'left', 'center', 'right'}, 8.0)
    check('A_ultrasonic_3', all_us, sorted(node.us_seen))
    check('A_battery_state', node.spin_until(lambda: node.battery_seen, 5.0))
    check('A_diagnostics', node.spin_until(lambda: node.diag_seen, 5.0))

    tf_ok, tf_err = node.tf_ok(5.0)
    check('A_tf_odom_base_footprint', tf_ok, tf_err)

    req = GetEntityState.Request()
    req.name = 'cerberus'
    res = node.call(node.entity_cli, req, 8.0)
    ent_ok = res is not None and bool(getattr(res, 'success', False))
    check('A_get_entity_state', ent_ok,
          None if res is None else (res.success, round(res.state.pose.position.x, 3)))
    metrics['entity_state_ok'] = ent_ok

    # 闭环位移
    r = node.set_mode('waypoint')
    check('A_set_mode_waypoint', r is not None and r.success)
    node.spin_for(0.4)
    x_odom0, x_gt0 = node.odom_x(), node.gt_x()
    node.drive(0.2, 2.0)
    x_odom1, x_gt1 = node.odom_x(), node.gt_x()
    d_gt = x_gt1 - x_gt0
    d_odom = x_odom1 - x_odom0
    diff = abs(x_gt1 - x_odom1)
    metrics['A_move'] = {'gt_dx': d_gt, 'odom_dx': d_odom, 'pos_diff': diff}
    check('A_gt_dx_gt_0.15', d_gt > 0.15, round(d_gt, 4))
    check('A_odom_dx_gt_0.10', d_odom > 0.10, round(d_odom, 4))
    check('A_pos_diff_lt_0.25', diff < 0.25, round(diff, 4))

    # estop 锁存 -> 不动 -> 解除恢复
    r = node.set_estop(True)
    check('A_estop_set_true', r is not None and r.success)
    node.spin_for(0.5)
    x0 = node.gt_x()
    node.drive(0.2, 1.0)
    x1 = node.gt_x()
    d_estop = x1 - x0
    r = node.set_estop(False)
    check('A_estop_clear', r is not None and r.success)
    node.spin_for(0.5)
    x2 = node.gt_x()
    node.drive(0.2, 1.5)
    x3 = node.gt_x()
    d_recover = x3 - x2
    metrics['A_estop'] = {'blocked_dx': d_estop, 'recover_dx': d_recover}
    check('A_estop_blocks_lt_0.04', d_estop < 0.04, round(d_estop, 4))
    check('A_estop_recover_gt_0.08', d_recover > 0.08, round(d_recover, 4))

    # 原地转向时 odom 与真值航向需一致（p3d twist 是世界系，需转车体系）
    gy0, oy0 = node.gt_yaw(), node.odom_yaw()
    xg0, yg0 = node.gt.pose.pose.position.x, node.gt.pose.pose.position.y
    node.drive(0.0, 1.5, w=0.7)
    gy1, oy1 = node.gt_yaw(), node.odom_yaw()
    xg1, yg1 = node.gt.pose.pose.position.x, node.gt.pose.pose.position.y
    d_gyaw = math.atan2(math.sin(gy1 - gy0), math.cos(gy1 - gy0))
    d_oyaw = math.atan2(math.sin(oy1 - oy0), math.cos(oy1 - oy0))
    yaw_err = abs(math.atan2(math.sin(gy1 - oy1), math.cos(gy1 - oy1)))
    turn_drift = math.hypot(xg1 - xg0, yg1 - yg0)
    pos_err = math.hypot(node.odom_x() - xg1,
                         node.odom.pose.pose.position.y - yg1)
    metrics['A_turn'] = {'gt_dyaw': d_gyaw, 'odom_dyaw': d_oyaw,
                         'yaw_err': yaw_err, 'turn_pos_dx': turn_drift,
                         'pos_err': pos_err}
    check('A_turn_gt_yaw_gt_0.2', abs(d_gyaw) > 0.2, round(d_gyaw, 4))
    check('A_turn_odom_yaw_err_lt_0.15', yaw_err < 0.15, round(yaw_err, 4))
    check('A_turn_pos_err_lt_0.25', pos_err < 0.25, round(pos_err, 4))


def case_b_false(node, metrics):
    r = node.set_mode('waypoint')
    check('B_false_mode_waypoint', r is not None and r.success)
    node.spin_for(0.4)
    x0 = node.gt_x()
    node.drive(0.025, 2.0)
    x1 = node.gt_x()
    dx = x1 - x0
    metrics['gt_dx'] = dx
    check('B_false_deadband_blocks_lt_0.01', dx < 0.01, round(dx, 4))


def case_b_true(node, metrics):
    r = node.set_mode('waypoint')
    check('B_true_mode_waypoint', r is not None and r.success)
    node.spin_for(0.4)
    x0 = node.gt_x()
    # 抖振周期约 0.72s（8 帧满幅 + 28 帧零），2s 窗口内相位随机；拉长到 4s
    # 让位移稳定超过阈值（仍远高于 false 档的 0）。
    node.drive(0.025, 4.0)
    x1 = node.gt_x()
    dx = x1 - x0
    metrics['gt_dx'] = dx
    check('B_true_compensation_moves_gt_0.02', dx > 0.02, round(dx, 4))


def case_c(node, metrics):
    r = node.set_mode('waypoint')
    check('C_mode_waypoint', r is not None and r.success)
    node.spin_for(0.4)
    o0, g0 = node.odom_x(), node.gt_x()
    node.drive(0.2, 2.0)
    o1, g1 = node.odom_x(), node.gt_x()
    do, dg = o1 - o0, g1 - g0
    ratio = (do / dg) if dg > 1e-6 else None
    metrics.update({'odom_dx': do, 'gt_dx': dg, 'ratio': ratio})
    check('C_odom_gt_ratio_1.02_1.12',
          ratio is not None and 1.02 <= ratio <= 1.12,
          (round(do, 4), round(dg, 4), None if ratio is None else round(ratio, 4)))


def case_d(node, metrics):
    r = node.set_mode('waypoint')
    check('D_mode_waypoint', r is not None and r.success)
    node.spin_for(0.4)
    o0, g0 = node.odom_x(), node.gt_x()
    node.drive(0.2, 1.5)
    o1, g1 = node.odom_x(), node.gt_x()
    do, dg = o1 - o0, g1 - g0
    metrics.update({'odom_dx': do, 'gt_dx': dg})
    check('D_gt_moves_gt_0.1', dg > 0.1, round(dg, 4))
    check('D_odom_stalled_lt_0.03', do < 0.03, round(do, 4))


def main():
    rclpy.init()
    try:
        run_case('A_ideal', ['firmware_model:=ideal', 'driver_compensation:=false'], case_a)
        run_case('B_physical_false', ['firmware_model:=physical', 'driver_compensation:=false'],
                 case_b_false)
        run_case('B_physical_true', ['firmware_model:=physical', 'driver_compensation:=true'],
                 case_b_true)
        run_case('C_physical_odom_scale', ['firmware_model:=physical',
                                           'driver_compensation:=false'], case_c)
        run_case('D_stall_both', ['firmware_model:=ideal', 'firmware_stall:=both'], case_d)
    finally:
        try:
            rclpy.shutdown()
        except Exception:
            pass
        cleanup()

    payload = {'fails': FAILS, 'results': RESULTS}
    with open(os.path.join(LOG_DIR, 'chassis_closed_loop_result.json'), 'w',
              encoding='utf-8') as f:
        json.dump(payload, f, ensure_ascii=False, indent=2)
    if FAILS:
        print('RESULT: FAIL ->', ', '.join(FAILS))
        return 1
    print('RESULT: PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
