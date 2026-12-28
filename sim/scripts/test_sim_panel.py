#!/usr/bin/env python3
"""Task 2: sim_panel（原样复用 TOOLS/web/panel.py）无头联调测试。"""
import json
import math
import os
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request

os.environ.setdefault('ROS_DOMAIN_ID', '0')
import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import GetState

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.abspath(os.path.join(SIM_ROOT, '..'))
LOG_DIR = os.path.join(SIM_ROOT, 'logs')
os.makedirs(LOG_DIR, exist_ok=True)
CLEANUP = os.path.join(SIM_ROOT, 'scripts', 'cleanup_sim.sh')
LAUNCH_LOG = os.path.join(LOG_DIR, 'test_sim_panel_launch.log')
PANEL_LOG = os.path.join(LOG_DIR, 'test_sim_panel_panel.log')

ARGS = [
    'gui:=false', 'use_task:=true', 'task_mode:=idle',
    'follow_force_nav2:=false', 'use_vision:=false', 'use_person:=false',
    'use_voice_sim:=false', 'use_cloud:=false', 'use_mock_cloud:=false',
    'use_video:=true', 'use_probe:=true', 'use_chassis_driver:=true',
]

FAILS = []
OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name
          + ((' | ' + str(detail)) if detail != '' else ''), flush=True)
    if not ok:
        FAILS.append(name)


def cleanup():
    subprocess.run(['bash', CLEANUP], capture_output=True)


def free_port():
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    return port


def wait_for(pred, timeout, step=0.1):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try:
            if pred():
                return True
        except Exception:
            pass
        time.sleep(step)
    return False


def http_req(port, method, path, body=None, timeout=5.0):
    url = f'http://127.0.0.1:{port}{path}'
    data = None
    headers = {}
    if body is not None:
        data = json.dumps(body).encode('utf-8')
        headers['Content-Type'] = 'application/json'
    req = urllib.request.Request(url, data=data, method=method, headers=headers)
    try:
        with OPENER.open(req, timeout=timeout) as r:
            return r.status, r.headers.get('Content-Type', ''), r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.headers.get('Content-Type', ''), e.read()
    except Exception as e:
        return None, '', str(e).encode()


def http_json(port, method, path, body=None, timeout=5.0):
    code, ctype, raw = http_req(port, method, path, body, timeout)
    try:
        data = json.loads(raw.decode('utf-8')) if raw else {}
    except Exception:
        data = {'_raw': raw[:200].decode('utf-8', 'replace')}
    return code, ctype, data


def get_state(port):
    return http_json(port, 'GET', '/api/state')[2]


def get_pose(port):
    code, _ctype, data = http_json(port, 'GET', '/probe/pose')
    if code != 200:
        return None
    p = data.get('pose') or {}
    if 'x' not in p or 'y' not in p:
        return None
    return float(p['x']), float(p['y'])


def send_command(port, ctype, payload=None, timeout=5.0):
    code, _ct, data = http_json(
        port, 'POST', '/api/command',
        {'command_type': ctype, 'payload': payload or {}}, timeout)
    return code, data


def wait_ack(port, msg_id, timeout=5.0):
    def pred():
        st = get_state(port)
        for ack in st.get('acks') or []:
            if ack.get('msg_id') == msg_id:
                return ack.get('ok') is True
        return False
    return wait_for(pred, timeout)


class LifecycleProbe(Node):
    def __init__(self):
        super().__init__('test_sim_panel_probe')
        self.lifecycle_clients = {}
        for name in ('bt_navigator', 'controller_server', 'planner_server',
                     'behavior_server', 'smoother_server',
                     'velocity_smoother'):
            self.lifecycle_clients[name] = self.create_client(
                GetState, f'/{name}/get_state')

    def all_active(self):
        for cli in self.lifecycle_clients.values():
            if not cli.service_is_ready():
                return False
            fut = cli.call_async(GetState.Request())
            t0 = time.monotonic()
            while not fut.done() and time.monotonic() - t0 < 0.5:
                rclpy.spin_once(self, timeout_sec=0.02)
            if not fut.done() or fut.result() is None:
                return False
            if fut.result().current_state.id != 3:
                return False
        return True


def start_panel(port):
    env = os.environ.copy()
    env['NO_PROXY'] = '*'
    env['no_proxy'] = '*'
    lf = open(PANEL_LOG, 'w')
    proc = subprocess.Popen(
        ['/usr/bin/python3', os.path.join(SIM_ROOT, 'scripts', 'sim_panel.py'),
         '--port', str(port)],
        cwd=REPO_ROOT, env=env, stdout=lf, stderr=subprocess.STDOUT)
    return proc, lf


def stop_panel(proc, lf):
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=3)
    try:
        lf.close()
    except Exception:
        pass


def main():
    cleanup()
    launch_log = open(LAUNCH_LOG, 'w')
    launch = subprocess.Popen(
        ['ros2', 'launch', 'cerberus_sim', 'full.launch.py'] + ARGS,
        cwd=REPO_ROOT, stdout=launch_log, stderr=subprocess.STDOUT)
    port = free_port()
    panel, panel_lf = start_panel(port)
    rclpy.init()
    node = LifecycleProbe()
    panel2, panel2_lf = None, None
    try:
        # 0) 面板进程与静态页先起来（sim_panel.py 缺失时快速失败）
        up = wait_for(
            lambda: http_req(port, 'GET', '/', timeout=0.5)[0] == 200, 15.0)
        check('panel_up', up, open(PANEL_LOG, errors='ignore').read()[-800:])
        if not up:
            return 1

        code, _ct, body = http_req(port, 'GET', '/')
        check('home_200', code == 200, code)
        check('home_title', 'Cerberus 控制台' in body.decode('utf-8', 'replace'))
        code, _ct, body = http_req(port, 'GET', '/m')
        check('mobile_200', code == 200, code)
        code, _ct, body = http_req(port, 'GET', '/ui/assets/core.js')
        check('static_core_js_200', code == 200 and len(body) > 100, code)

        # 1) MQTT 连接 + 遥测
        def state_ready():
            st = get_state(port)
            return bool(st.get('connected')) and bool(st.get('telemetry'))
        connected = wait_for(state_ready, 60.0)
        st = get_state(port)
        check('panel_mqtt_connected', connected, st.get('last_error'))
        check('telemetry_present', bool(st.get('telemetry')),
              list((st.get('telemetry') or {}).keys())[:8])

        # 2) Nav2 lifecycle 全 active
        t0 = time.monotonic()
        active = False
        while time.monotonic() - t0 < 120.0:
            if node.all_active():
                active = True
                break
            rclpy.spin_once(node, timeout_sec=0.1)
        check('nav2_all_active', active, round(time.monotonic() - t0, 1))

        # 3) 地图/探针/视频
        def map_ok():
            code, _ct, data = http_json(port, 'GET', '/probe/map/meta')
            return code == 200 and data.get('has_map') is True
        check('probe_map_meta_has_map', wait_for(map_ok, 30.0))

        cam_state = {}

        def cam_ok():
            try:
                req = urllib.request.Request(f'http://127.0.0.1:{port}/cam')
                with OPENER.open(req, timeout=5.0) as r:
                    cam_state['code'] = r.status
                    cam_state['ct'] = r.headers.get('Content-Type', '')
                    cam_state['bytes'] = len(r.read1(256) or b'')
                return True
            except Exception:
                return False
        check('cam_stream_200_multipart', wait_for(cam_ok, 25.0), cam_state)
        check('cam_content_type',
              'multipart/x-mixed-replace' in cam_state.get('ct', ''),
              cam_state.get('ct'))

        st = get_state(port)
        pose = st.get('pose') or {}
        p = pose.get('pose') or {}
        check('state_pose_xy_present',
              isinstance(p.get('x'), (int, float))
              and isinstance(p.get('y'), (int, float)), p)

        # 4) mode.set teleop
        code, data = send_command(port, 'mode.set', {'mode': 'teleop'})
        msg_id = data.get('msg_id', '')
        check('mode_set_teleop_ack_ok',
              code == 200 and wait_ack(port, msg_id, 5.0), data)
        check('mode_set_teleop_telemetry',
              wait_for(lambda: (get_state(port).get('telemetry') or {}).get('mode') == 'teleop', 5.0))

        # 5) /api/teleop 按键 1.5s -> 位移
        p0 = get_pose(port)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.5:
            http_json(port, 'POST', '/api/teleop', {'vx': 0.15, 'wz': 0.0, 'ensure': True}, timeout=2.0)
            time.sleep(0.1)
        http_json(port, 'POST', '/api/teleop', {'vx': 0.0, 'wz': 0.0, 'ensure': True}, timeout=2.0)
        code, data = send_command(port, 'teleop.disable', {})
        check('teleop_disable_ack_ok',
              code == 200 and wait_ack(port, data.get('msg_id', ''), 5.0), data)
        time.sleep(0.5)
        p1 = get_pose(port)
        disp = -1.0 if not p0 or not p1 else math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        check('teleop_moves_robot', disp > 0.05, round(disp, 3))

        # 6) safety.estop 锁存 -> teleop 不动 -> clear_estop 恢复
        code, data = send_command(port, 'safety.estop', {})
        check('estop_ack_ok',
              code == 200 and wait_ack(port, data.get('msg_id', ''), 5.0), data)
        check('estop_telemetry_true', wait_for(
            lambda: (get_state(port).get('telemetry') or {}).get('estop') is True, 6.0))
        time.sleep(0.8)
        p2 = get_pose(port)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.2:
            http_json(port, 'POST', '/api/teleop', {'vx': 0.15, 'wz': 0.0, 'ensure': True}, timeout=2.0)
            time.sleep(0.1)
        http_json(port, 'POST', '/api/teleop', {'vx': 0.0, 'wz': 0.0, 'ensure': True}, timeout=2.0)
        time.sleep(0.4)
        p3 = get_pose(port)
        disp_estop = -1.0 if not p2 or not p3 else math.hypot(p3[0] - p2[0], p3[1] - p2[1])
        check('estop_blocks_teleop', 0.0 <= disp_estop < 0.03, round(disp_estop, 3))
        code, data = send_command(port, 'safety.clear_estop', {})
        check('clear_estop_ack_ok',
              code == 200 and wait_ack(port, data.get('msg_id', ''), 5.0), data)
        check('estop_telemetry_false', wait_for(
            lambda: (get_state(port).get('telemetry') or {}).get('estop') is False, 6.0))
        send_command(port, 'teleop.disable', {})

        # 7) nav.goto_indoor (-1.6, -0.4) -> 到点
        goal = (-1.6, -0.4)
        code, data = send_command(port, 'nav.goto_indoor',
                                  {'x': goal[0], 'y': goal[1], 'frame_id': 'map'})
        check('nav_goto_indoor_ack_ok',
              code == 200 and wait_ack(port, data.get('msg_id', ''), 6.0), data)
        hit = {}

        def at_goal():
            p = get_pose(port)
            if p is None:
                return False
            hit['d'] = math.hypot(p[0] - goal[0], p[1] - goal[1])
            hit['p'] = p
            return hit['d'] <= 0.35
        reached = wait_for(at_goal, 75.0, step=0.3)
        check('nav_reaches_goal', reached,
              {k: (round(v, 3) if isinstance(v, float) else v) for k, v in hit.items()})
        code, data = send_command(port, 'nav.cancel', {})
        check('nav_cancel_ack_ok',
              code == 200 and wait_ack(port, data.get('msg_id', ''), 5.0), data)

        # 8) 探针不可用降级：首页仍 200，/probe 非 200，进程存活
        stop_panel(panel, panel_lf)
        panel = None
        port2 = free_port()
        env = os.environ.copy()
        env['NO_PROXY'] = '*'
        env['no_proxy'] = '*'
        panel2_lf = open(PANEL_LOG + '.degraded', 'w')
        panel2 = subprocess.Popen(
            ['/usr/bin/python3', os.path.join(SIM_ROOT, 'scripts', 'sim_panel.py'),
             '--port', str(port2), '--probe', 'http://127.0.0.1:1'],
            cwd=REPO_ROOT, env=env, stdout=panel2_lf, stderr=subprocess.STDOUT)
        up2 = wait_for(
            lambda: http_req(port2, 'GET', '/', timeout=0.5)[0] == 200, 10.0)
        check('degraded_home_200', up2)
        code, _ct, _body = http_req(port2, 'GET', '/probe/map/meta')
        check('degraded_probe_non_200', code is not None and code != 200, code)
        check('degraded_process_alive', panel2.poll() is None)

        log_text = open(LAUNCH_LOG, errors='ignore').read()
        check('no_crash_in_launch_log',
              'process has died' not in log_text
              and 'Traceback (most recent call last)' not in log_text,
              [ln for ln in log_text.splitlines() if 'died' in ln.lower()][:3])
    finally:
        if panel is not None:
            stop_panel(panel, panel_lf)
        if panel2 is not None:
            stop_panel(panel2, panel2_lf)
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        try:
            launch.terminate()
            launch.wait(timeout=5)
        except Exception:
            try:
                launch.kill()
            except Exception:
                pass
        try:
            launch_log.close()
        except Exception:
            pass
        cleanup()

    if FAILS:
        print('RESULT: FAIL ->', ', '.join(FAILS), flush=True)
        return 1
    print('RESULT: PASS', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
