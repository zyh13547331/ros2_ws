#!/usr/bin/env python3
"""mini_mqtt_broker —— 本地最小 MQTT 3.1.1 broker（仅用于仿真，替代 mosquitto）。

支持匿名 CONNECT/CONNACK、SUBSCRIBE/SUBACK（# / + 通配）、PUBLISH QoS0/QoS1
（QoS1 回 PUBACK）、PINGREQ/PINGRESP、DISCONNECT；每条收到的 PUBLISH 写一行
JSON 到日志文件。同模块提供最小同步客户端函数 mqtt_publish / mqtt_subscribe_once。

用法：mini_mqtt_broker --host 127.0.0.1 --port 1883 --log <jsonl>
"""
import argparse
import asyncio
import json
import os
import signal
import socket
import sys
import time


def encode_remaining_length(n):
    out = bytearray()
    while True:
        digit = n % 128
        n //= 128
        if n > 0:
            digit |= 0x80
        out.append(digit)
        if n == 0:
            break
    return bytes(out)


def encode_string(s):
    if isinstance(s, str):
        s = s.encode('utf-8')
    return len(s).to_bytes(2, 'big') + s


def topic_matches(filt, topic):
    f = filt.split('/')
    t = topic.split('/')
    i = 0
    while i < len(f):
        if f[i] == '#':
            return True
        if i >= len(t):
            return False
        if f[i] != '+' and f[i] != t[i]:
            return False
        i += 1
    return i == len(t)


def build_publish(topic, payload, qos=0, retain=False, packet_id=1):
    if isinstance(topic, str):
        topic = topic.encode('utf-8')
    if isinstance(payload, str):
        payload = payload.encode('utf-8')
    body = encode_string(topic)
    if qos > 0:
        body += packet_id.to_bytes(2, 'big')
    body += payload
    first = 0x30 | ((qos & 0x03) << 1) | (1 if retain else 0)
    return bytes([first]) + encode_remaining_length(len(body)) + body


def _recv_exact(sock, n):
    buf = b''
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError('connection closed')
        buf += chunk
    return buf


def _read_packet(sock):
    first = _recv_exact(sock, 1)[0]
    ptype, flags = first >> 4, first & 0x0F
    mult, length = 1, 0
    while True:
        b = _recv_exact(sock, 1)[0]
        length += (b & 0x7F) * mult
        if not (b & 0x80):
            break
        mult *= 128
    body = _recv_exact(sock, length) if length else b''
    return ptype, flags, body


def _build_connect(client_id, keepalive=60):
    vh = encode_string('MQTT') + bytes([4, 0x02]) + keepalive.to_bytes(2, 'big')
    body = vh + encode_string(client_id)
    return b'\x10' + encode_remaining_length(len(body)) + body


def _parse_publish(flags, body):
    qos = (flags >> 1) & 0x03
    retain = bool(flags & 0x01)
    tlen = int.from_bytes(body[:2], 'big')
    topic = body[2:2 + tlen].decode('utf-8', errors='replace')
    rest = body[2 + tlen:]
    packet_id = None
    if qos > 0:
        packet_id = int.from_bytes(rest[:2], 'big')
        rest = rest[2:]
    return topic, rest, qos, retain, packet_id


# ------------------------------------------------------------------ broker

class _Client:
    def __init__(self, writer):
        self.writer = writer
        self.lock = asyncio.Lock()
        self.subs = {}          # topic_filter -> qos
        self.next_pid = 0

    def next_packet_id(self):
        self.next_pid = (self.next_pid % 65535) + 1
        return self.next_pid

    async def send(self, data):
        async with self.lock:
            try:
                self.writer.write(data)
                await self.writer.drain()
            except Exception:
                pass


class Broker:
    def __init__(self, log_path=''):
        self.log_path = log_path
        self.clients = set()
        if log_path:
            d = os.path.dirname(os.path.abspath(log_path))
            if d:
                os.makedirs(d, exist_ok=True)
            with open(log_path, 'w', encoding='utf-8'):
                pass

    def log_publish(self, topic, payload, qos, retain):
        if not self.log_path:
            return
        entry = {
            'ts': time.time(),
            'topic': topic,
            'payload': payload.decode('utf-8', errors='replace'),
            'qos': qos,
            'retain': retain,
        }
        try:
            with open(self.log_path, 'a', encoding='utf-8') as f:
                f.write(json.dumps(entry, ensure_ascii=False) + '\n')
                f.flush()
        except Exception:
            pass

    async def _read_packet(self, reader):
        try:
            first = (await reader.readexactly(1))[0]
            ptype, flags = first >> 4, first & 0x0F
            mult, length = 1, 0
            while True:
                b = (await reader.readexactly(1))[0]
                length += (b & 0x7F) * mult
                if not (b & 0x80):
                    break
                mult *= 128
            body = await reader.readexactly(length) if length else b''
            return ptype, flags, body
        except (asyncio.IncompleteReadError, ConnectionError):
            return None

    async def handle_client(self, reader, writer):
        client = _Client(writer)
        self.clients.add(client)
        try:
            while True:
                pkt = await self._read_packet(reader)
                if pkt is None:
                    break
                ptype, flags, body = pkt
                keep = await self.dispatch(client, ptype, flags, body)
                if not keep:
                    break
        finally:
            self.clients.discard(client)
            try:
                writer.close()
                await writer.wait_closed()
            except Exception:
                pass

    async def dispatch(self, client, ptype, flags, body):
        if ptype == 1:      # CONNECT
            await client.send(b'\x20\x02\x00\x00')
            return True
        if ptype == 3:      # PUBLISH
            topic, payload, qos, retain, pid = _parse_publish(flags, body)
            if qos == 1 and pid is not None:
                await client.send(b'\x40\x02' + pid.to_bytes(2, 'big'))
            self.log_publish(topic, payload, qos, retain)
            for c in list(self.clients):
                matched_qos = None
                for filt, sub_qos in c.subs.items():
                    if topic_matches(filt, topic):
                        matched_qos = sub_qos if matched_qos is None else min(matched_qos, sub_qos)
                if matched_qos is None:
                    continue
                out_qos = 1 if matched_qos >= 1 else 0
                out_pid = c.next_packet_id() if out_qos > 0 else 1
                pkt = build_publish(topic, payload, qos=out_qos, retain=retain,
                                    packet_id=out_pid)
                await c.send(pkt)
            return True
        if ptype == 4:      # PUBACK
            return True
        if ptype == 8:      # SUBSCRIBE
            pid = body[:2]
            rest = body[2:]
            codes = bytearray()
            while len(rest) >= 3:
                tlen = int.from_bytes(rest[:2], 'big')
                if len(rest) < 2 + tlen + 1:
                    break
                filt = rest[2:2 + tlen].decode('utf-8', errors='replace')
                req_qos = rest[2 + tlen]
                rest = rest[2 + tlen + 1:]
                granted = 1 if req_qos >= 1 else 0
                client.subs[filt] = granted
                codes.append(granted)
            ack_body = pid + bytes(codes)
            await client.send(b'\x90' + encode_remaining_length(len(ack_body)) + ack_body)
            return True
        if ptype == 10:     # UNSUBSCRIBE
            pid = body[:2]
            rest = body[2:]
            while len(rest) >= 2:
                tlen = int.from_bytes(rest[:2], 'big')
                if len(rest) < 2 + tlen:
                    break
                filt = rest[2:2 + tlen].decode('utf-8', errors='replace')
                rest = rest[2 + tlen:]
                client.subs.pop(filt, None)
            await client.send(b'\xb0\x02' + pid)
            return True
        if ptype == 12:     # PINGREQ
            await client.send(b'\xd0\x00')
            return True
        if ptype == 14:     # DISCONNECT
            return False
        return True

    async def close_all(self):
        for c in list(self.clients):
            try:
                c.writer.close()
                await c.writer.wait_closed()
            except Exception:
                pass
        self.clients.clear()


async def _amain(args):
    broker = Broker(args.log)
    server = await asyncio.start_server(broker.handle_client, args.host, args.port)
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGTERM, signal.SIGINT):
        try:
            loop.add_signal_handler(sig, stop.set)
        except NotImplementedError:
            pass
    print(f'mini_mqtt_broker listening on {args.host}:{args.port}', flush=True)
    try:
        async with server:
            await stop.wait()
    finally:
        await broker.close_all()
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=1883)
    ap.add_argument('--log', default='')
    args = ap.parse_args(argv)
    try:
        return asyncio.run(_amain(args))
    except KeyboardInterrupt:
        return 0


# ------------------------------------------------------------------ 最小客户端

def mqtt_publish(host, port, topic, payload, qos=1):
    if isinstance(payload, str):
        payload = payload.encode('utf-8')
    if qos not in (0, 1):
        raise ValueError('only qos 0/1 supported')
    sock = socket.create_connection((host, port), timeout=5.0)
    sock.settimeout(5.0)
    try:
        cid = f'sim-pub-{os.getpid()}-{int(time.time() * 1000) % 100000}'
        sock.sendall(_build_connect(cid))
        ptype, _f, body = _read_packet(sock)
        if ptype != 2 or body[:2] != b'\x00\x00':
            raise RuntimeError(f'CONNACK failed: {ptype} {body.hex()}')
        pid = 1
        sock.sendall(build_publish(topic, payload, qos=qos, packet_id=pid))
        if qos == 1:
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                ptype, _f, body = _read_packet(sock)
                if ptype == 4 and body[:2] == pid.to_bytes(2, 'big'):
                    break
        sock.sendall(b'\xe0\x00')
    finally:
        sock.close()


def mqtt_subscribe_once(host, port, topic, timeout=3.0):
    end = time.monotonic() + timeout
    sock = socket.create_connection((host, port), timeout=max(0.1, timeout))
    try:
        cid = f'sim-sub-{os.getpid()}-{int(time.time() * 1000) % 100000}'
        sock.sendall(_build_connect(cid))
        sock.settimeout(max(0.1, end - time.monotonic()))
        ptype, _f, body = _read_packet(sock)
        if ptype != 2:
            return []
        sub_body = (1).to_bytes(2, 'big') + encode_string(topic) + b'\x01'
        sock.sendall(b'\x82' + encode_remaining_length(len(sub_body)) + sub_body)
        got_suback = False
        while time.monotonic() < end:
            sock.settimeout(max(0.05, end - time.monotonic()))
            ptype, flags, body = _read_packet(sock)
            if ptype == 9:
                got_suback = True
                continue
            if ptype == 3 and got_suback:
                t, payload, qos, _retain, pid = _parse_publish(flags, body)
                if qos == 1 and pid is not None:
                    try:
                        sock.sendall(b'\x40\x02' + pid.to_bytes(2, 'big'))
                    except Exception:
                        pass
                try:
                    sock.sendall(b'\xe0\x00')
                except Exception:
                    pass
                return [(t, payload)]
        return []
    except (socket.timeout, ConnectionError, OSError):
        return []
    finally:
        sock.close()


if __name__ == '__main__':
    sys.exit(main())
