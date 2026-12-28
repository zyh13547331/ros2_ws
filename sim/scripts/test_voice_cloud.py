#!/usr/bin/env python3
"""Task 8: sim_voice_text + 真实 cloud_gateway_node + mock_cloud_server 闭环。"""
import json
import os
import subprocess
import sys
import time
import urllib.request

os.environ.setdefault('ROS_DOMAIN_ID', '0')

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool
from cerberus_msgs.srv import SetMode

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = os.path.join(SIM_ROOT, 'logs')
os.makedirs(LOG_DIR, exist_ok=True)
CLEANUP = os.path.join(SIM_ROOT, 'scripts', 'cleanup_sim.sh')
MOCK_LOG = os.path.join(LOG_DIR, 'mock_cloud_requests.jsonl')

ARGS = [
    'use_slam:=false', 'use_nav:=false', 'use_task:=true', 'task_mode:=idle',
    'follow_force_nav2:=false', 'use_vision:=false', 'use_person:=false',
    'use_voice_sim:=true', 'use_cloud:=true', 'use_mock_cloud:=true',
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


def http_health(url, timeout=1.0):
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        with opener.open(url, timeout=timeout) as r:
            return r.status, json.loads(r.read().decode('utf-8'))
    except Exception as e:
        return None, str(e)


def read_mock_log():
    if not os.path.isfile(MOCK_LOG):
        return []
    out = []
    with open(MOCK_LOG, encoding='utf-8') as f:
        for ln in f:
            ln = ln.strip()
            if not ln:
                continue
            try:
                out.append(json.loads(ln))
            except Exception:
                pass
    return out


class Probe(Node):
    def __init__(self):
        super().__init__('test_voice_cloud_probe')
        self.texts = []
        self.intents = []
        self.replies = []
        self.gateway_states = []
        self.mode_states = []
        self.create_subscription(String, '/cerberus/voice/text',
                                 lambda m: self.texts.append(m.data), 10)
        self.create_subscription(String, '/cerberus/voice/intent',
                                 lambda m: self.intents.append(m.data), 10)
        self.create_subscription(String, '/cerberus/voice/reply',
                                 lambda m: self.replies.append(m.data), 10)
        self.create_subscription(String, '/cerberus/voice/gateway_state',
                                 lambda m: self.gateway_states.append(m.data), 10)
        self.create_subscription(String, '/cerberus/mode/state',
                                 lambda m: self.mode_states.append(m.data), 10)
        self.pub_voice = self.create_publisher(String, '/sim/voice_input', 10)
        self.mode_cli = self.create_client(SetMode, '/cerberus/mode/set_mode')
        self.release_cli = self.create_client(SetBool, '/cerberus/voice/release_mic')

    def send_voice(self, text):
        m = String()
        m.data = text
        self.pub_voice.publish(m)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def spin_until(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not pred():
            rclpy.spin_once(self, timeout_sec=0.03)
        return pred()

    def _call(self, cli, req, timeout=5.0):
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
        req.vision_enabled = True
        req.enable_classes = []
        return self._call(self.mode_cli, req)

    def release_mic(self, hold):
        req = SetBool.Request()
        req.data = hold
        return self._call(self.release_cli, req)


def main():
    cleanup()
    try:
        os.remove(MOCK_LOG)
    except OSError:
        pass

    log_path = os.path.join(LOG_DIR, 'test_voice_cloud.log')
    lf = open(log_path, 'w')
    proc = subprocess.Popen(['ros2', 'launch', 'cerberus_sim', 'full.launch.py'] + ARGS,
                            stdout=lf, stderr=subprocess.STDOUT)
    rclpy.init()
    node = Probe()
    try:
        healthy = node.spin_until(lambda: http_health('http://127.0.0.1:8300/health')[0] == 200, 20.0)
        code, body = http_health('http://127.0.0.1:8300/health')
        check('mock_cloud_health', healthy and code == 200 and body.get('ok') is True, body)

        srv_ok = node.spin_until(
            lambda: node.mode_cli.service_is_ready() and node.release_cli.service_is_ready(), 15.0)
        check('services_ready', srv_ok)
        check('mode_service_exists', node.mode_cli.service_is_ready())
        check('release_mic_exists', node.release_cli.service_is_ready())
        if not srv_ok:
            print('[voice_cloud] launch log tail:', open(log_path, errors='ignore').read()[-2000:])
        cloud_up = node.spin_until(lambda: 'cloud_gateway' in node.get_node_names(), 12.0)
        check('cloud_gateway_up', cloud_up, sorted(n for n in node.get_node_names() if 'cloud' in n or 'voice' in n))
        if cloud_up:
            node.spin_for(1.0)   # 等 DDS 发现完成

        rel = node.release_mic(True)
        check('release_mic_success', rel is not None and rel.success is True,
              None if rel is None else rel.message)
        rel2 = node.release_mic(False)
        check('release_mic_free', rel2 is not None and rel2.success is True)

        # 1) 本地关键词命令
        node.send_voice('开始跟随')
        got_text = node.spin_until(lambda: '开始跟随' in node.texts, 3.0)
        check('local_text_published', got_text, node.texts[-1:] if node.texts else None)
        got_intent = node.spin_until(
            lambda: any(json.loads(x).get('mode') == 'follow' for x in node.intents
                        if x.startswith('{')), 3.0)
        check('local_intent_mode', got_intent, node.intents[-1:] if node.intents else None)
        got_follow = node.spin_until(lambda: any('follow' in s for s in node.mode_states), 2.0)
        check('local_mode_follow', got_follow, node.mode_states[-3:])

        r = node.set_mode('idle')
        check('set_idle_1', r is not None and r.success)
        node.spin_until(lambda: node.mode_states and 'idle' in node.mode_states[-1], 2.0)

        # 2) 云端动作：mock /chat 返回 mode.set follow（无需提前发 awake）
        node.replies.clear()
        node.send_voice('进入跟随')
        logged = node.spin_until(
            lambda: any(e.get('text') == '进入跟随' and e.get('path') == '/chat'
                        for e in read_mock_log()), 8.0)
        check('cloud_chat_logged', logged, read_mock_log()[-3:])
        got_reply = node.spin_until(
            lambda: any('好的' in json.loads(x).get('text', '') for x in node.replies
                        if x.startswith('{')), 8.0)
        check('cloud_reply_ok', got_reply, node.replies[-1:] if node.replies else None)
        cloud_follow = node.spin_until(lambda: any('follow' in s for s in node.mode_states[-5:]), 3.0)
        check('cloud_action_mode_follow', cloud_follow, node.mode_states[-5:])

        r = node.set_mode('idle')
        check('set_idle_2', r is not None and r.success)
        node.spin_until(lambda: node.mode_states and 'idle' in node.mode_states[-1], 2.0)

        # 3) /chat 404 回退 /ask
        before = len(read_mock_log())
        node.replies.clear()
        node.send_voice('触发回退')
        got_ask_reply = node.spin_until(
            lambda: any('已回退到问答接口' in json.loads(x).get('text', '')
                        for x in node.replies if x.startswith('{')), 10.0)
        check('fallback_ask_reply', got_ask_reply, node.replies[-1:] if node.replies else None)
        entries = read_mock_log()[before:]
        paths = [e.get('path') for e in entries if e.get('text') == '触发回退']
        idx_chat = next((i for i, p in enumerate(paths) if p == '/chat'), -1)
        idx_ask = next((i for i, p in enumerate(paths) if p == '/ask'), -1)
        check('fallback_chat_then_ask', idx_chat >= 0 and idx_ask > idx_chat, paths)

        check('gateway_state_received', len(node.gateway_states) >= 1, len(node.gateway_states))
        log_text = open(log_path, errors='ignore').read()
        check('no_fatal_tts_errors',
              'process has died' not in log_text and 'terminate called' not in log_text
              and 'Traceback (most recent call last)' not in log_text,
              [ln for ln in log_text.splitlines() if 'cloud_gateway' in ln][-3:])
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
