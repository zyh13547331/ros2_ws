#!/usr/bin/env python3
"""Task 1: sim/vendor/paho 最小兼容层测试（对 mini_mqtt_broker + 分片解析）。"""
import json
import os
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.abspath(os.path.join(SIM_ROOT, '..'))
INSTALL = os.path.join(REPO_ROOT, 'build', 'sim', 'install')
SCRIPT = os.path.join(REPO_ROOT, 'sim', 'cerberus_sim', 'scripts')
sys.path.insert(0, SCRIPT)
sys.path.insert(0, os.path.join(SIM_ROOT, 'vendor'))

from mini_mqtt_broker import mqtt_publish  # noqa: E402

FAILS = []


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name
          + ((' | ' + str(detail)) if detail != '' else ''), flush=True)
    if not ok:
        FAILS.append(name)


def wait_for(pred, timeout=5.0, step=0.05):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(step)
    return False


def part_broker():
    exe = os.path.join(INSTALL, 'lib', 'cerberus_sim', 'mini_mqtt_broker')
    tmp = tempfile.mkdtemp(prefix='paho_shim_')
    log_path = os.path.join(tmp, 'broker.jsonl')
    port = 18831
    proc = subprocess.Popen(
        [exe, '--host', '127.0.0.1', '--port', str(port), '--log', log_path],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        up = wait_for(lambda: _port_open(port), 5.0)
        check('broker_listening', up)
        if not up:
            return
        import paho.mqtt.client as mqtt
        from paho.mqtt.client import CallbackAPIVersion
        check('api_version2_exists',
              getattr(CallbackAPIVersion, 'VERSION2', None) is not None)

        connected = []
        messages = []
        disconnected = []
        client = mqtt.Client(CallbackAPIVersion.VERSION2,
                             client_id='shim-test', clean_session=True)
        client.on_connect = lambda c, u, f, rc, *a: connected.append(rc)
        client.on_disconnect = lambda c, u, *a: disconnected.append(True)
        client.on_message = lambda c, u, m: messages.append(
            (m.topic, bytes(m.payload)))
        client.reconnect_delay_set(0.2, 0.5)
        client.connect_async('127.0.0.1', port, keepalive=30)
        client.loop_start()
        check('on_connect_rc0', wait_for(lambda: 0 in connected, 5.0), connected)
        check('thread_daemon', bool(client._thread and client._thread.daemon))
        client.subscribe('t/#', qos=1)
        time.sleep(0.3)
        mqtt_publish('127.0.0.1', port, 't/sub', '{"v":1}', qos=1)
        ok = wait_for(lambda: any(t == 't/sub' and b'{"v":1}' in p for t, p in messages), 4.0)
        check('subscriber_receives_publish', ok, messages)
        info = client.publish('t/up', json.dumps({'n': 2}), qos=1)
        check('publish_rc0', getattr(info, 'rc', None) == 0, getattr(info, 'rc', None))
        log_ok = wait_for(lambda: _log_has(log_path, 't/up', '"n": 2'), 4.0)
        check('publish_reaches_broker_log', log_ok)

        # 杀 broker 触发 on_disconnect，客户端线程不崩
        proc.send_signal(signal.SIGTERM)
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
        check('on_disconnect_called', wait_for(lambda: len(disconnected) > 0, 4.0))
        client.loop_stop()
    finally:
        if proc.poll() is None:
            proc.kill()
        try:
            proc.wait(timeout=2)
        except Exception:
            pass


def part_fragmented():
    """假服务端把一条 QoS1 PUBLISH 逐字节发来，验证分片解析与 PUBACK。"""
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('127.0.0.1', 0))
    srv.listen(1)
    port = srv.getsockname()[1]
    got_puback = []
    stop = threading.Event()

    def recv_exact(c, n):
        buf = b''
        while len(buf) < n:
            chunk = c.recv(n - len(buf))
            if not chunk:
                raise ConnectionError('closed')
            buf += chunk
        return buf

    def read_pkt(c):
        first = recv_exact(c, 1)[0]
        mult, length = 1, 0
        while True:
            b = recv_exact(c, 1)[0]
            length += (b & 0x7F) * mult
            if not (b & 0x80):
                break
            mult *= 128
        return first >> 4, first & 0x0F, recv_exact(c, length)

    def serve():
        try:
            srv.settimeout(5.0)
            c, _ = srv.accept()
            c.settimeout(3.0)
            ptype, _flags, _body = read_pkt(c)          # CONNECT
            if ptype == 1:
                c.sendall(b'\x20\x02\x00\x00')          # CONNACK
            ptype, _flags, body = read_pkt(c)           # SUBSCRIBE
            if ptype == 8:
                pid = body[:2]
                c.sendall(b'\x90\x03' + pid + b'\x01')   # SUBACK qos1
            # 逐字节发一条 QoS1 PUBLISH（topic='t/x', pid=7, payload='{"a":1}'）
            topic = b't/x'
            payload = b'{"a":1}'
            import struct
            var = struct.pack('!H', len(topic)) + topic + b'\x00\x07' + payload
            pkt = bytes([0x32, len(var)]) + var
            for b in pkt:
                c.sendall(bytes([b]))
                time.sleep(0.01)
            ptype, _flags, body = read_pkt(c)           # PUBACK from client
            if ptype == 4:
                got_puback.append(True)
            # 直接关掉，触发断线
            c.close()
        except Exception:
            pass
        finally:
            stop.set()

    t = threading.Thread(target=serve, daemon=True)
    t.start()
    import paho.mqtt.client as mqtt
    messages = []
    connected = []
    client = mqtt.Client(client_id='frag', clean_session=True)
    client.on_connect = lambda c, u, f, rc, *a: connected.append(rc)
    client.on_message = lambda c, u, m: messages.append((m.topic, bytes(m.payload)))
    client.connect_async('127.0.0.1', port, keepalive=30)
    client.loop_start()
    check('frag_connected', wait_for(lambda: 0 in connected, 4.0), connected)
    client.subscribe('t/#', qos=1)
    ok = wait_for(lambda: messages == [('t/x', b'{"a":1}')], 4.0)
    check('frag_publish_parsed', ok, messages)
    check('qos1_puback_sent', wait_for(lambda: bool(got_puback), 2.0))
    client.loop_stop()
    stop.wait(1.0)
    srv.close()


def _port_open(port):
    try:
        s = socket.create_connection(('127.0.0.1', port), timeout=0.3)
        s.close()
        return True
    except OSError:
        return False


def _log_has(path, topic, needle):
    try:
        with open(path, 'r', encoding='utf-8', errors='ignore') as f:
            for line in f:
                try:
                    entry = json.loads(line)
                except ValueError:
                    continue
                if entry.get('topic') == topic and needle in str(entry.get('payload', '')):
                    return True
    except OSError:
        pass
    return False


def main():
    part_fragmented()
    part_broker()
    if FAILS:
        print('FAILED: ' + ', '.join(FAILS), flush=True)
        return 1
    print('ALL PASS', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
