#!/usr/bin/env python3
"""Task 7: mock_cloud_server 规则匹配 /chat、/ask 回退与请求日志。"""
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.abspath(os.path.join(SIM_ROOT, '..'))
INSTALL = os.path.join(REPO_ROOT, 'build', 'sim', 'install')
RULES = os.path.join(SIM_ROOT, 'config', 'mock_cloud_rules.yaml')
FAILS = []


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name + ((' | ' + str(detail)) if detail != '' else ''), flush=True)
    if not ok:
        FAILS.append(name)


def http_json(url, payload=None, timeout=3.0):
    data = None
    headers = {}
    if payload is not None:
        data = json.dumps(payload).encode('utf-8')
        headers['Content-Type'] = 'application/json'
    req = urllib.request.Request(url, data=data, headers=headers)
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        with opener.open(req, timeout=timeout) as r:
            return r.status, json.loads(r.read().decode('utf-8'))
    except urllib.error.HTTPError as e:
        body = e.read().decode('utf-8', errors='ignore')
        try:
            j = json.loads(body)
        except Exception:
            j = body
        return e.code, j


def main():
    exe = os.path.join(INSTALL, 'lib', 'cerberus_sim', 'mock_cloud_server')
    check('exe_installed', os.path.isfile(exe) and os.access(exe, os.X_OK), exe)
    check('rules_exist', os.path.isfile(RULES), RULES)
    if FAILS:
        print('RESULT: FAIL ->', ', '.join(FAILS))
        return 1

    tmp = tempfile.mkdtemp(prefix='mock_cloud_')
    log_path = os.path.join(tmp, 'requests.jsonl')
    port = 18300
    base = f'http://127.0.0.1:{port}'
    lf = open(os.path.join(tmp, 'server.out'), 'w')
    proc = subprocess.Popen([exe, '--host', '127.0.0.1', '--port', str(port),
                             '--rules', RULES, '--log', log_path],
                            stdout=lf, stderr=subprocess.STDOUT)
    try:
        health = None
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5.0:
            try:
                code, health = http_json(base + '/health', timeout=1.0)
                if code == 200:
                    break
            except Exception:
                time.sleep(0.1)
        check('health', isinstance(health, dict) and health.get('ok') is True, health)

        code, j = http_json(base + '/chat', {
            'robot_id': 'cerberus_01', 'session': 's1', 'text': '进入跟随', 'context': {}})
        check('chat_rule_status', code == 200, code)
        check('chat_rule_reply', j.get('reply') == '好的' and j.get('speak') == '好的', j)
        acts = j.get('actions') or []
        check('chat_rule_action',
              len(acts) == 1 and acts[0].get('command_type') == 'mode.set'
              and (acts[0].get('args') or {}).get('mode') == 'follow'
              and j.get('end_session') is False, acts)

        code, j = http_json(base + '/chat', {
            'robot_id': 'cerberus_01', 'session': 's1', 'text': '随便聊聊', 'context': {}})
        check('chat_default', code == 200 and j.get('reply') == '收到' and j.get('actions') == [], j)

        code, j = http_json(base + '/chat', {
            'robot_id': 'cerberus_01', 'session': 's1', 'text': '触发回退', 'context': {}})
        check('chat_fallback_404', code == 404, (code, j))

        code, j = http_json(base + '/ask', {'robot_id': 'cerberus_01', 'session': 's1', 'text': 'x'})
        ans = j.get('reply') or j.get('answer') if isinstance(j, dict) else ''
        check('ask_reply_nonempty', code == 200 and bool(ans), (code, j))

        time.sleep(0.2)
        lines = []
        if os.path.isfile(log_path):
            with open(log_path) as f:
                lines = [ln for ln in f.read().splitlines() if ln.strip()]
        parsed = []
        for ln in lines:
            try:
                parsed.append(json.loads(ln))
            except Exception:
                pass
        check('log_jsonl', len(parsed) >= 5 and len(parsed) == len(lines), len(lines))
        check('log_fields', all(all(k in e for k in ('path', 'text', 'matched')) for e in parsed),
              parsed[-1] if parsed else None)
        check('log_contains_chat_and_ask',
              any(e['path'] == '/chat' for e in parsed) and any(e['path'] == '/ask' for e in parsed))
    finally:
        try:
            proc.send_signal(signal.SIGTERM)
            rc = proc.wait(timeout=5)
        except Exception:
            try:
                proc.kill()
                rc = proc.wait(timeout=3)
            except Exception:
                rc = -999
        try:
            lf.close()
        except Exception:
            pass
        check('sigterm_clean_exit', rc in (0, -signal.SIGTERM), rc)
        shutil.rmtree(tmp, ignore_errors=True)
    if FAILS:
        print('RESULT: FAIL ->', ', '.join(FAILS))
        return 1
    print('RESULT: PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
