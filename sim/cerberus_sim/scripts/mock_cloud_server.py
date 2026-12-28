#!/usr/bin/env python3
"""mock_cloud_server —— 本地 mock 云端 HTTP 服务（替代云服务商）。

路由：GET /health、POST /chat、POST /ask；按 YAML 规则匹配返回，请求写 JSONL 日志。
用法：mock_cloud_server --host 127.0.0.1 --port 8300 --rules <yaml> --log <jsonl>
"""
import argparse
import json
import os
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import yaml


class MockCloud:
    def __init__(self, rules_path, log_path):
        with open(rules_path, 'r', encoding='utf-8') as f:
            cfg = yaml.safe_load(f) or {}
        self.rules = cfg.get('rules') or []
        self.default_body = (cfg.get('default') or {}).get('body') or {
            'reply': '收到', 'speak': '收到', 'actions': [], 'end_session': False}
        self.ask_default = cfg.get('ask_default') or {'reply': '本地回退回答'}
        self.log_path = log_path
        self.lock = threading.Lock()
        if log_path:
            os.makedirs(os.path.dirname(os.path.abspath(log_path)), exist_ok=True)

    def match(self, text):
        for rule in self.rules:
            m = str(rule.get('match', ''))
            if m and m in text:
                return rule
        return None

    def log(self, entry):
        if not self.log_path:
            return
        with self.lock:
            with open(self.log_path, 'a', encoding='utf-8') as f:
                f.write(json.dumps(entry, ensure_ascii=False) + '\n')
                f.flush()

    def handle_chat(self, text):
        rule = self.match(text)
        if rule is None:
            return 200, self.default_body, 'default'
        status = int(rule.get('status', 200))
        body = rule.get('body') or {}
        return status, body, str(rule.get('match'))

    def handle_ask(self, text):
        rule = self.match(text)
        if rule is not None and rule.get('ask_body') is not None:
            return 200, rule['ask_body'], str(rule.get('match'))
        return 200, self.ask_default, ('default' if rule is None else str(rule.get('match')))


def make_handler(cloud):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, fmt, *args):
            pass

        def _send(self, status, obj):
            data = json.dumps(obj, ensure_ascii=False).encode('utf-8')
            self.send_response(status)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            try:
                self.wfile.write(data)
            except BrokenPipeError:
                pass

        def do_GET(self):
            path = self.path.split('?', 1)[0]
            if path == '/health':
                cloud.log({'ts': time.time(), 'path': '/health', 'text': '', 'matched': 'health'})
                self._send(200, {'ok': True})
            else:
                self._send(404, {'error': 'not found'})

        def do_POST(self):
            path = self.path.split('?', 1)[0]
            try:
                n = int(self.headers.get('Content-Length', '0') or '0')
                raw = self.rfile.read(n) if n > 0 else b'{}'
                payload = json.loads(raw.decode('utf-8') or '{}')
            except Exception:
                self._send(400, {'error': 'bad json'})
                return
            text = str(payload.get('text', '')) if isinstance(payload, dict) else ''
            if path == '/chat':
                status, body, matched = cloud.handle_chat(text)
            elif path == '/ask':
                status, body, matched = cloud.handle_ask(text)
            else:
                cloud.log({'ts': time.time(), 'path': path, 'text': text,
                           'matched': 'unknown', 'status': 404})
                self._send(404, {'error': 'not found'})
                return
            cloud.log({'ts': time.time(), 'path': path, 'text': text,
                       'matched': matched, 'status': status})
            self._send(status, body)

    return Handler


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=8300)
    ap.add_argument('--rules', default=os.path.join(os.path.dirname(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        'config', 'mock_cloud_rules.yaml'))
    ap.add_argument('--log', default='')
    args = ap.parse_args()

    cloud = MockCloud(args.rules, args.log)
    server = ThreadingHTTPServer((args.host, args.port), make_handler(cloud))
    server.daemon_threads = True

    def on_term(_signum, _frame):
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, on_term)
    signal.signal(signal.SIGINT, on_term)
    print(f'mock_cloud_server listening on http://{args.host}:{args.port} rules={args.rules}',
          flush=True)
    try:
        server.serve_forever(poll_interval=0.2)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        server.server_close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
