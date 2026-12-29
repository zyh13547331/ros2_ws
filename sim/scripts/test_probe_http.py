#!/usr/bin/env python3
"""Task 12: 真实 ros_probe_cpp --read-only HTTP 接口验证（127.0.0.1:8095）。"""
import json
import math
import os
import subprocess
import sys
import time
import urllib.error
import urllib.request

os.environ.setdefault('ROS_DOMAIN_ID', '0')
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = os.path.join(SIM_ROOT, 'logs')
os.makedirs(LOG_DIR, exist_ok=True)
CLEANUP = os.path.join(SIM_ROOT, 'scripts', 'cleanup_sim.sh')
BASE = 'http://127.0.0.1:8095'
PNG_SIG = b'\x89PNG\r\n\x1a\n'

ARGS = [
    'use_slam:=true', 'use_nav:=false', 'use_task:=false',
    'use_vision:=false', 'use_person:=false', 'use_voice_sim:=false',
    'use_cloud:=false', 'use_mock_cloud:=false', 'use_video:=false',
    'use_monitor:=false', 'use_mqtt_broker:=false', 'use_probe:=true',
    'use_chassis_driver:=false',
]

FAILS = []


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name + ((' | ' + str(detail)) if detail != '' else ''), flush=True)
    if not ok:
        FAILS.append(name)


def cleanup():
    subprocess.run(['bash', CLEANUP], capture_output=True)


def http_req(method, path, data=None, timeout=5.0):
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    headers = {'Content-Type': 'application/json'} if data is not None else {}
    req = urllib.request.Request(BASE + path, data=data, method=method, headers=headers)
    try:
        with opener.open(req, timeout=timeout) as r:
            return r.status, r.headers.get('Content-Type', ''), r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.headers.get('Content-Type', ''), e.read()
    except Exception as e:
        return None, '', str(e).encode()


def http_json(path, timeout=5.0):
    code, ctype, body = http_req('GET', path, timeout=timeout)
    try:
        return code, json.loads(body.decode('utf-8'))
    except Exception:
        return code, None


class OdomProbe(Node):
    def __init__(self):
        super().__init__('test_probe_http_probe')
        self.odom = None
        self.create_subscription(Odometry, '/odom', self._odom, 20)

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


def main():
    cleanup()
    log_path = os.path.join(LOG_DIR, 'test_probe_http.log')
    lf = open(log_path, 'w')
    proc = subprocess.Popen(['ros2', 'launch', 'cerberus_sim', 'full.launch.py'] + ARGS,
                            stdout=lf, stderr=subprocess.STDOUT)
    rclpy.init()
    node = OdomProbe()
    try:
        # 等 /health 可用
        deadline = time.monotonic() + 25.0
        health_code, health = None, None
        while time.monotonic() < deadline:
            health_code, health = http_json('/health', timeout=1.5)
            if health_code == 200:
                break
            time.sleep(0.3)
        check('health_200', health_code == 200 and isinstance(health, dict), (health_code, health))

        # 等 SLAM 出 /map 且 odom/tf 就绪
        map_code, map_meta = None, None
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            map_code, map_meta = http_json('/map/meta', timeout=2.0)
            if map_code == 200 and isinstance(map_meta, dict) and map_meta.get('has_map') is True:
                break
            node.spin_for(0.3)
        check('map_meta_has_map', map_code == 200 and isinstance(map_meta, dict)
              and map_meta.get('has_map') is True, map_meta)
        check('map_meta_fields',
              isinstance(map_meta, dict) and map_meta.get('width', 0) > 0
              and map_meta.get('height', 0) > 0 and 'resolution' in map_meta,
              {k: map_meta.get(k) for k in ('ok', 'has_map', 'width', 'height', 'resolution')}
              if isinstance(map_meta, dict) else map_meta)

        # 等 /odom 数据
        odom_ok = node.spin_until(lambda: node.odom is not None, 10.0)
        check('odom_available', odom_ok)
        node.spin_for(1.0)

        code, status = http_json('/status')
        check('status_200_json', code == 200 and isinstance(status, dict), (code, status))
        code, pose = http_json('/pose')
        check('pose_200_json', code == 200 and isinstance(pose, dict) and pose.get('ok') is True,
              (code, pose))
        check('pose_has_position',
              isinstance(pose, dict) and (
                  isinstance(pose.get('pose'), dict) and 'x' in pose['pose'] and 'y' in pose['pose']
                  or isinstance(pose.get('odom'), dict) and 'x' in pose['odom']
                  and 'y' in pose['odom']),
              pose)
        if isinstance(pose, dict) and node.odom is not None:
            ox = node.odom.pose.pose.position.x
            oy = node.odom.pose.pose.position.y
            cand = pose.get('pose') if isinstance(pose.get('pose'), dict) else pose.get('odom')
            if isinstance(cand, dict) and 'x' in cand:
                dx = cand['x'] - ox
                dy = cand['y'] - oy
                dist = math.hypot(dx, dy)
                limit = 1.0 if cand.get('frame') == 'map' else 0.5
                check('pose_matches_odom', dist < limit,
                      {'pose': (cand.get('x'), cand.get('y'), cand.get('frame')),
                       'odom': (round(ox, 3), round(oy, 3)), 'dist': round(dist, 3), 'limit': limit})
            else:
                check('pose_matches_odom', False, cand)
        else:
            check('pose_matches_odom', False, 'no odom/pose')

        code, scan = http_json('/scan.json')
        check('scan_200_json', code == 200 and isinstance(scan, dict), (code, scan))
        code, system = http_json('/system')
        check('system_200_json', code == 200 and isinstance(system, dict), (code, system))
        code, modules = http_json('/modules')
        check('modules_200_json', code == 200 and isinstance(modules, dict), (code, modules))

        code, ctype, png = http_req('GET', '/map.png', timeout=8.0)
        check('map_png_200', code == 200, code)
        check('map_png_content_type', 'image/png' in ctype, ctype)
        check('map_png_signature', png[:8] == PNG_SIG and len(png) > 100,
              (png[:8].hex(), len(png)))

        code, poi = http_json('/poi.json')
        check('poi_200_json', code == 200 and isinstance(poi, dict), (code, poi))

        # 仿真探针与实车一致可写：POST /modules 保存配置（仿真需重启生效），
        # 不能再 403；非法请求才被拒。
        code, ctype, body = http_req(
            'POST', '/modules',
            data=json.dumps({'modules': {'use_lidar': True}}).encode('utf-8'),
            timeout=5.0)
        try:
            pj = json.loads(body.decode('utf-8'))
        except Exception:
            pj = None
        check('post_modules_saved', code == 200 and isinstance(pj, dict) and pj.get('ok') is True,
              (code, pj))
        code, ctype, body = http_req(
            'POST', '/modules',
            data=b'{}', timeout=5.0)
        try:
            pj2 = json.loads(body.decode('utf-8'))
        except Exception:
            pj2 = None
        check('post_modules_invalid_rejected',
              code is not None and code >= 400 and isinstance(pj2, dict) and not pj2.get('ok', True),
              (code, pj2))
        node.spin_for(0.5)
        code2, health2 = http_json('/health')
        check('health_after_post_200', code2 == 200 and isinstance(health2, dict),
              (code2, health2))
        check('probe_process_alive', proc.poll() is None, proc.poll())

        log_text = open(log_path, errors='ignore').read()
        check('no_crash_in_launch_log',
              'process has died' not in log_text
              and 'Traceback (most recent call last)' not in log_text,
              [ln for ln in log_text.splitlines() if 'died' in ln.lower()][:3])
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
