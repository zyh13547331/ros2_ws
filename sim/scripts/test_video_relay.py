#!/usr/bin/env python3
"""Task 9: 真实 mjpeg_relay 视频链路验证（HTTP 127.0.0.1:8090）。"""
import json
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
from geometry_msgs.msg import Twist

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = os.path.join(SIM_ROOT, 'logs')
os.makedirs(LOG_DIR, exist_ok=True)
CLEANUP = os.path.join(SIM_ROOT, 'scripts', 'cleanup_sim.sh')
BASE = 'http://127.0.0.1:8090'

ARGS = [
    'use_slam:=false', 'use_nav:=false', 'use_task:=false',
    'use_vision:=false', 'use_person:=false', 'use_voice_sim:=false',
    'use_cloud:=false', 'use_mock_cloud:=false', 'use_video:=true',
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


def http_get(path, timeout=2.0):
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        with opener.open(BASE + path, timeout=timeout) as r:
            return r.status, r.headers.get('Content-Type', ''), r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.headers.get('Content-Type', ''), e.read()
    except Exception as e:
        return None, '', str(e).encode()


def port_open(port):
    s = socket.socket()
    s.settimeout(0.5)
    try:
        s.connect(('127.0.0.1', port))
        return True
    except Exception:
        return False
    finally:
        s.close()


def main():
    cleanup()
    log_path = os.path.join(LOG_DIR, 'test_video_relay.log')
    lf = open(log_path, 'w')
    proc = subprocess.Popen(['ros2', 'launch', 'cerberus_sim', 'full.launch.py'] + ARGS,
                            stdout=lf, stderr=subprocess.STDOUT)
    port_released = False
    try:
        code, ctype, body = None, '', b''
        deadline = time.monotonic() + 25.0
        health = None
        while time.monotonic() < deadline:
            code, ctype, body = http_get('/health', timeout=1.0)
            if code == 200:
                try:
                    health = json.loads(body.decode('utf-8'))
                    if health.get('ok') is True and health.get('frames', 0) > 0:
                        break
                except Exception:
                    pass
            time.sleep(0.3)
        check('health_200', code == 200 and isinstance(health, dict), (code, health))
        check('health_frames_nonzero', isinstance(health, dict) and health.get('frames', 0) > 0,
              None if not isinstance(health, dict) else health.get('frames'))
        if isinstance(health, dict):
            check('health_topic', health.get('topic') == '/camera/color/image_raw', health.get('topic'))
            f1, s1 = health.get('frames', 0), health.get('seq', 0)
            time.sleep(0.7)
            c2, _, b2 = http_get('/health', timeout=1.0)
            h2 = json.loads(b2.decode('utf-8')) if c2 == 200 else {}
            check('health_frames_grow', h2.get('frames', 0) > f1 or h2.get('seq', 0) > s1,
                  (f1, s1, h2.get('frames'), h2.get('seq')))
            check('health_ok_fresh', h2.get('ok') is True, h2)

        c1, t1, snap1 = http_get('/snapshot', timeout=3.0)
        check('snapshot_200', c1 == 200, c1)
        check('snapshot_content_type', 'image/jpeg' in t1, t1)
        check('snapshot_jpeg_soi', snap1[:2] == b'\xff\xd8', snap1[:4].hex())
        check('snapshot_size', len(snap1) > 1000, len(snap1))
        # 静态场景渲染结果可能逐帧完全一致；让小车原地前进一小段，验证画面随相机更新
        rclpy.init()
        drv = Node('test_video_relay_driver')
        pub = drv.create_publisher(Twist, '/cmd_vel', 10)
        tw = Twist()
        tw.linear.x = 0.08
        end = time.monotonic() + 0.8
        while time.monotonic() < end:
            pub.publish(tw)
            rclpy.spin_once(drv, timeout_sec=0.05)
        stop = Twist()
        for _ in range(5):
            pub.publish(stop)
            rclpy.spin_once(drv, timeout_sec=0.03)
        time.sleep(0.4)
        drv.destroy_node()
        rclpy.shutdown()
        c2, t2, snap2 = http_get('/snapshot', timeout=3.0)
        check('snapshot_second_200', c2 == 200, c2)
        check('snapshot_updates', snap2[:2] == b'\xff\xd8' and snap2 != snap1,
              (len(snap1), len(snap2), snap1 == snap2))

        # 提前停 launch 并清理，验证 8090 端口释放
        try:
            proc.terminate()
            proc.wait(timeout=5)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass
        cleanup()
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and port_open(8090):
            time.sleep(0.2)
        port_released = not port_open(8090)
        check('port_8090_released', port_released)
    finally:
        try:
            proc.terminate()
            proc.wait(timeout=3)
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
