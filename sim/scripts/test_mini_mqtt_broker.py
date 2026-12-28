#!/usr/bin/env python3
"""Task 10: mini_mqtt_broker 与最小 MQTT 3.1.1 客户端测试。"""
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.abspath(os.path.join(SIM_ROOT, '..'))
INSTALL = os.path.join(REPO_ROOT, 'build', 'sim', 'install')
SCRIPT = os.path.join(REPO_ROOT, 'sim', 'cerberus_sim', 'scripts')

sys.path.insert(0, SCRIPT)
from mini_mqtt_broker import (  # noqa: E402
    encode_remaining_length, mqtt_publish, encode_string,
)

FAILS = []


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name + ((' | ' + str(detail)) if detail != '' else ''), flush=True)
    if not ok:
        FAILS.append(name)


def recv_exact(sock, n):
    buf = b''
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError('closed')
        buf += chunk
    return buf


def read_packet(sock):
    first = recv_exact(sock, 1)[0]
    ptype, flags = first >> 4, first & 0x0F
    mult, length = 1, 0
    while True:
        b = recv_exact(sock, 1)[0]
        length += (b & 0x7F) * mult
        if not (b & 0x80):
            break
        mult *= 128
    body = recv_exact(sock, length) if length else b''
    return ptype, flags, body


def build_connect(client_id='test-client'):
    vh = encode_string('MQTT') + bytes([4, 0x02]) + (60).to_bytes(2, 'big')
    payload = encode_string(client_id)
    body = vh + payload
    return bytes([0x10]) + encode_remaining_length(len(body)) + body


def build_subscribe(packet_id, topic, qos=1):
    body = packet_id.to_bytes(2, 'big') + encode_string(topic) + bytes([qos])
    return bytes([0x82]) + encode_remaining_length(len(body)) + body


def main():
    exe = os.path.join(INSTALL, 'lib', 'cerberus_sim', 'mini_mqtt_broker')
    check('exe_installed', os.path.isfile(exe) and os.access(exe, os.X_OK), exe)
    if FAILS:
        print('RESULT: FAIL ->', ', '.join(FAILS))
        return 1

    tmp = tempfile.mkdtemp(prefix='mini_mqtt_')
    log_path = os.path.join(tmp, 'broker.jsonl')
    port = 18830
    lf = open(os.path.join(tmp, 'broker.out'), 'w')
    proc = subprocess.Popen([exe, '--host', '127.0.0.1', '--port', str(port), '--log', log_path],
                            stdout=lf, stderr=subprocess.STDOUT)
    sock_a = None
    try:
        deadline = time.monotonic() + 5.0
        up = False
        while time.monotonic() < deadline:
            try:
                s = socket.create_connection(('127.0.0.1', port), timeout=0.5)
                s.close()
                up = True
                break
            except Exception:
                time.sleep(0.1)
        check('broker_listening', up)
        if not up:
            print('broker out tail:', open(os.path.join(tmp, 'broker.out')).read()[-1000:])
            return 1

        # 1) 分片 CONNECT：每次发 1~3 字节，200ms 内收到 CONNACK
        c = socket.create_connection(('127.0.0.1', port), timeout=2.0)
        connect = build_connect('frag-client')
        sizes = [1, 2, 1, 3, 2, 1, 2, 1]
        idx = 0
        for n in sizes:
            if idx >= len(connect):
                break
            c.sendall(connect[idx:idx + n])
            idx += n
            time.sleep(0.01)
        if idx < len(connect):
            c.sendall(connect[idx:])
        c.settimeout(0.2)
        t0 = time.monotonic()
        try:
            ptype, flags, body = read_packet(c)
            dt = time.monotonic() - t0
            check('fragmented_connect_connack',
                  ptype == 2 and flags == 0 and body == b'\x00\x00' and dt <= 0.2,
                  (ptype, flags, body.hex(), round(dt, 3)))
        except Exception as exc:
            check('fragmented_connect_connack', False, repr(exc))
        c.close()

        # 2) client A 订阅通配主题
        sock_a = socket.create_connection(('127.0.0.1', port), timeout=2.0)
        sock_a.sendall(build_connect('client-a'))
        ptype, _f, body = read_packet(sock_a)
        check('client_a_connack', ptype == 2 and body == b'\x00\x00', (ptype, body.hex()))
        sock_a.sendall(build_subscribe(1, 'cerberus/+/task_status', qos=1))
        sock_a.settimeout(1.0)
        ptype, flags, body = read_packet(sock_a)
        check('subscribe_suback',
              ptype == 9 and body[:2] == b'\x00\x01' and body[2:] == b'\x01',
              (ptype, body.hex()))

        # 3) client B 发布 QoS1 匹配主题 -> B 收到 PUBACK，A 收到 PUBLISH
        mqtt_publish('127.0.0.1', port, 'cerberus/cerberus_01/task_status',
                     b'{"state":"idle"}', qos=1)
        sock_a.settimeout(1.0)
        try:
            ptype, flags, body = read_packet(sock_a)
            tlen = int.from_bytes(body[:2], 'big')
            topic = body[2:2 + tlen].decode('utf-8')
            qos = (flags >> 1) & 0x03
            rest = body[2 + tlen:]
            if qos > 0:
                rest = rest[2:]
            check('client_a_receives_publish',
                  ptype == 3 and topic == 'cerberus/cerberus_01/task_status'
                  and rest == b'{"state":"idle"}', (ptype, topic, rest))
        except Exception as exc:
            check('client_a_receives_publish', False, repr(exc))

        # 4) 不匹配主题不投递给 A
        mqtt_publish('127.0.0.1', port, 'cerberus/cerberus_01/position',
                     b'{"x":0}', qos=1)
        sock_a.settimeout(0.3)
        got_none = False
        try:
            ptype, flags, body = read_packet(sock_a)
            got_none = False
            detail = ('unexpected', ptype, body[:30])
        except socket.timeout:
            got_none = True
            detail = 'timeout'
        except Exception as exc:
            got_none = True
            detail = repr(exc)
        check('nonmatching_topic_not_delivered', got_none, detail)

        # 5) 日志 jsonl 包含该条发布
        time.sleep(0.2)
        lines = []
        if os.path.isfile(log_path):
            with open(log_path, encoding='utf-8') as f:
                lines = [ln for ln in f.read().splitlines() if ln.strip()]
        parsed = []
        for ln in lines:
            try:
                parsed.append(json.loads(ln))
            except Exception:
                pass
        check('log_jsonl_valid', len(parsed) >= 2 and len(parsed) == len(lines), len(lines))
        hit = [e for e in parsed
               if e.get('topic') == 'cerberus/cerberus_01/task_status']
        check('log_contains_publish',
              bool(hit) and hit[-1].get('payload') == '{"state":"idle"}'
              and hit[-1].get('qos') == 1 and hit[-1].get('retain') is False,
              hit[-1] if hit else parsed[-2:])
    finally:
        try:
            if sock_a:
                sock_a.close()
        except Exception:
            pass
        rc = None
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
        check('sigterm_clean_exit', rc == 0, rc)
        shutil.rmtree(tmp, ignore_errors=True)
    if FAILS:
        print('RESULT: FAIL ->', ', '.join(FAILS))
        return 1
    print('RESULT: PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
