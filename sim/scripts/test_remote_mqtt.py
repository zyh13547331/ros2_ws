#!/usr/bin/env python3
"""Task 11: monitor_node + remote_bridge + mini_mqtt_broker 全链路测试。"""
import json
import math
import os
import subprocess
import sys
import time

os.environ.setdefault('ROS_DOMAIN_ID', '0')

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from cerberus_msgs.srv import SetMode

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.abspath(os.path.join(SIM_ROOT, '..'))
sys.path.insert(0, os.path.join(REPO_ROOT, 'sim', 'cerberus_sim', 'scripts'))
from mini_mqtt_broker import mqtt_publish  # noqa: E402

LOG_DIR = os.path.join(SIM_ROOT, 'logs')
os.makedirs(LOG_DIR, exist_ok=True)
CLEANUP = os.path.join(SIM_ROOT, 'scripts', 'cleanup_sim.sh')
BROKER_LOG = os.path.join(LOG_DIR, 'mqtt_broker.jsonl')
TOPIC_PREFIX = 'cerberus/cerberus_01'

ARGS = [
    'use_slam:=false', 'use_nav:=false', 'use_task:=true', 'task_mode:=idle',
    'follow_force_nav2:=false', 'use_vision:=false', 'use_person:=false',
    'use_voice_sim:=false', 'use_cloud:=false', 'use_mock_cloud:=false',
    'use_video:=false', 'use_monitor:=true', 'use_mqtt_broker:=true',
    'use_probe:=false', 'use_chassis_driver:=false',
]

FAILS = []


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name + ((' | ' + str(detail)) if detail != '' else ''), flush=True)
    if not ok:
        FAILS.append(name)


def cleanup():
    subprocess.run(['bash', CLEANUP], capture_output=True)


def read_broker_log():
    if not os.path.isfile(BROKER_LOG):
        return []
    out = []
    with open(BROKER_LOG, encoding='utf-8') as f:
        for ln in f:
            ln = ln.strip()
            if not ln:
                continue
            try:
                out.append(json.loads(ln))
            except Exception:
                pass
    return out


def cmd(msg_id, ctype, payload=None):
    return json.dumps({
        'msg_id': msg_id,
        'ts': time.time(),
        'ttl_ms': 5000,
        'priority': 2,
        'command_type': ctype,
        'payload': payload or {},
    })


class Probe(Node):
    def __init__(self):
        super().__init__('test_remote_mqtt_probe')
        self.feedback = []      # list of (dict, recv_mono)
        self.mode_states = []   # (str, recv_mono)
        self.odom = None
        self.create_subscription(String, '/cerberus/remote/feedback',
                                 self._feedback, 50)
        self.create_subscription(String, '/cerberus/mode/state',
                                 self._mode, 10)
        self.create_subscription(Odometry, '/odom', self._odom, 20)
        self.mode_cli = self.create_client(SetMode, '/cerberus/mode/set_mode')

    def _feedback(self, m):
        try:
            obj = json.loads(m.data)
        except Exception:
            obj = {'raw': m.data}
        self.feedback.append((obj, time.monotonic()))

    def _mode(self, m):
        self.mode_states.append((m.data, time.monotonic()))

    def _odom(self, m):
        self.odom = m

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def spin_until(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not pred():
            rclpy.spin_once(self, timeout_sec=0.02)
        return pred()

    def wait_ack(self, msg_id, timeout=5.0, want_ok=True):
        def pred():
            for obj, _t in self.feedback:
                if obj.get('type') == 'ack' and obj.get('msg_id') == msg_id:
                    if not want_ok or obj.get('ok') is True:
                        return True
            return False
        return self.spin_until(pred, timeout)

    def last_ack(self, msg_id):
        for obj, _t in reversed(self.feedback):
            if obj.get('type') == 'ack' and obj.get('msg_id') == msg_id:
                return obj
        return None

    def set_mode_idle(self):
        if not self.mode_cli.wait_for_service(timeout_sec=5.0):
            return None
        req = SetMode.Request()
        req.mode = 'idle'
        req.vision_enabled = False
        req.enable_classes = []
        fut = self.mode_cli.call_async(req)
        end = time.monotonic() + 5.0
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
        return fut.result() if fut.done() else None

    def odom_x(self):
        return None if self.odom is None else self.odom.pose.pose.position.x


def main():
    cleanup()
    log_path = os.path.join(LOG_DIR, 'test_remote_mqtt.log')
    lf = open(log_path, 'w')
    proc = subprocess.Popen(['ros2', 'launch', 'cerberus_sim', 'full.launch.py'] + ARGS,
                            stdout=lf, stderr=subprocess.STDOUT)
    rclpy.init()
    node = Probe()
    try:
        # 1) broker 日志出现 task_status / position 上行
        up_ok = node.spin_until(
            lambda: any(e.get('topic') == TOPIC_PREFIX + '/task_status' for e in read_broker_log())
            and any(e.get('topic') == TOPIC_PREFIX + '/position' for e in read_broker_log()),
            20.0)
        entries = read_broker_log()
        topics = sorted(set(e.get('topic', '') for e in entries))
        check('upstream_task_status', any(t == TOPIC_PREFIX + '/task_status' for t in topics), topics)
        check('upstream_position', any(t == TOPIC_PREFIX + '/position' for t in topics), topics)
        check('upstream_within_window', up_ok)

        bridge_up = node.spin_until(
            lambda: 'remote_bridge' in node.get_node_names()
            and 'cerberus_monitor' in node.get_node_names(), 10.0)
        check('monitor_and_bridge_nodes', bridge_up,
              [n for n in node.get_node_names() if 'monitor' in n or 'bridge' in n])
        node.spin_for(1.0)
        if not up_ok:
            print('launch log tail:', open(log_path, errors='ignore').read()[-2500:])

        # 2) mode.get
        mqtt_publish('127.0.0.1', 1883, TOPIC_PREFIX + '/command',
                     cmd('m-get', 'mode.get', {}), qos=1)
        ok = node.wait_ack('m-get', 5.0)
        check('mode_get_ack_ok', ok, node.last_ack('m-get'))

        # 3) mode.set follow
        mqtt_publish('127.0.0.1', 1883, TOPIC_PREFIX + '/command',
                     cmd('m-set', 'mode.set', {'mode': 'follow'}), qos=1)
        ok = node.wait_ack('m-set', 5.0)
        check('mode_set_ack_ok', ok, node.last_ack('m-set'))
        follow = node.spin_until(
            lambda: any('follow' in d for d, _t in node.mode_states[-10:]), 2.0)
        check('mode_set_follow_effective', follow,
              [d for d, _ in node.mode_states[-4:]])

        # 用 MQTT mode.set 切回 idle，使 remote_bridge 的 base_mode_ 同步为 idle
        mqtt_publish('127.0.0.1', 1883, TOPIC_PREFIX + '/command',
                     cmd('m-set-idle', 'mode.set', {'mode': 'idle'}), qos=1)
        ok = node.wait_ack('m-set-idle', 5.0)
        check('mode_set_idle_ack_ok', ok, node.last_ack('m-set-idle'))
        idle_1 = node.spin_until(
            lambda: bool(node.mode_states) and 'idle' in node.mode_states[-1][0], 3.0)
        check('mode_set_idle_effective', idle_1,
              [d for d, _ in node.mode_states[-3:]])
        r = node.set_mode_idle()
        check('reset_idle_ok', r is not None and r.success)

        # 4) teleop.enable -> teleop.cmd 20Hz -> 位移 -> teleop.disable
        odom_ready = node.spin_until(lambda: node.odom is not None, 10.0)
        check('odom_available', odom_ready)
        mqtt_publish('127.0.0.1', 1883, TOPIC_PREFIX + '/command',
                     cmd('m-te1', 'teleop.enable', {'max_v': 0.2, 'max_w': 0.5}), qos=1)
        ok = node.wait_ack('m-te1', 5.0)
        check('teleop_enable_ack_ok', ok, node.last_ack('m-te1'))
        node.spin_until(
            lambda: bool(node.mode_states) and 'teleop' in node.mode_states[-1][0], 2.0)
        node.spin_for(0.4)
        x0 = node.odom_x()
        seq = 0
        t_start = time.monotonic()
        while time.monotonic() - t_start < 1.5:
            seq += 1
            mqtt_publish('127.0.0.1', 1883, TOPIC_PREFIX + '/command',
                         cmd(f'm-tc-{seq}', 'teleop.cmd', {'vx': 0.12, 'wz': 0.0}), qos=1)
            rclpy.spin_once(node, timeout_sec=0.01)
            target = t_start + seq / 20.0
            dt = target - time.monotonic()
            if dt > 0:
                time.sleep(dt)
        node.spin_for(0.2)
        x1 = node.odom_x()
        disp = -999.0 if (x0 is None or x1 is None) else (x1 - x0)
        check('teleop_moves_robot', disp > 0.05, round(disp, 4))
        check('odom_x_increasing', node.odom_x() > 0.0, node.odom_x())

        node.spin_until(lambda: any('teleop' in d for d, _t in node.mode_states), 2.0)
        n_before = len(node.mode_states)
        mqtt_publish('127.0.0.1', 1883, TOPIC_PREFIX + '/command',
                     cmd('m-te0', 'teleop.disable', {}), qos=1)
        ok = node.wait_ack('m-te0', 5.0)
        check('teleop_disable_ack_ok', ok, node.last_ack('m-te0'))
        idle_back = node.spin_until(
            lambda: bool(node.mode_states) and 'idle' in node.mode_states[-1][0]
            and any('idle' in d for d, _t in node.mode_states[n_before:]), 3.0)
        check('teleop_disable_back_idle', idle_back,
              [d for d, _ in node.mode_states[-4:]])

        # 5) 畸形 JSON 不崩，随后 mode.get 仍正常
        mqtt_publish('127.0.0.1', 1883, TOPIC_PREFIX + '/command', b'{bad', qos=1)
        node.spin_for(0.5)
        mqtt_publish('127.0.0.1', 1883, TOPIC_PREFIX + '/command',
                     cmd('m-get2', 'mode.get', {}), qos=1)
        ok = node.wait_ack('m-get2', 5.0)
        check('survives_bad_json_and_acks_mode_get', ok, node.last_ack('m-get2'))

        log_text = open(log_path, errors='ignore').read()
        check('no_crash_in_launch_log',
              'process has died' not in log_text and 'Traceback (most recent call last)' not in log_text,
              [ln for ln in log_text.splitlines() if 'died' in ln or 'died' in ln.lower()][:3])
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
