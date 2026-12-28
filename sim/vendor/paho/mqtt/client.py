"""Minimal paho-mqtt client subset (stdlib only) for TOOLS/web/panel.py.

Implements just what the board web panel uses:
  Client(api_or_client_id..., client_id=, clean_session=)
  username_pw_set, reconnect_delay_set, connect_async, loop_start, loop_stop
  subscribe, publish (QoS 0/1, returns object with .rc)
  on_connect / on_disconnect / on_message callbacks
"""
import select
import socket
import struct
import threading
import time


class CallbackAPIVersion:
    VERSION1 = 1
    VERSION2 = 2


class MQTTMessage:
    def __init__(self, topic, payload, qos=0, retain=False):
        self.topic = topic
        self.payload = payload
        self.qos = qos
        self.retain = retain


class MQTTMessageInfo:
    def __init__(self, rc, mid=0):
        self.rc = rc
        self.mid = mid

    def wait_for_publish(self, timeout=None):
        return self.rc == 0

    def is_published(self):
        return self.rc == 0


def _enc_len(n):
    out = bytearray()
    while True:
        b = n % 128
        n //= 128
        if n > 0:
            b |= 0x80
        out.append(b)
        if n == 0:
            break
    return bytes(out)


def _enc_str(s):
    b = s.encode('utf-8') if isinstance(s, str) else bytes(s)
    return struct.pack('!H', len(b)) + b


def _recv_exact(sock, n):
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError('socket closed')
        buf.extend(chunk)
    return bytes(buf)


class Client:
    def __init__(self, *args, client_id='', clean_session=True, userdata=None):
        # paho 1.x: Client(client_id=""); paho 2.x: Client(CallbackAPIVersion.VERSION2, client_id=...)
        if args:
            first = args[0]
            if isinstance(first, int):
                pass  # CallbackAPIVersion ignored (callbacks receive int rc)
            elif isinstance(first, str) and not client_id:
                client_id = first
        self.client_id = client_id or ('sim-%d' % id(self))
        self.clean_session = bool(clean_session)
        self.userdata = userdata
        self.on_connect = None
        self.on_disconnect = None
        self.on_message = None
        self._username = ''
        self._password = ''
        self._host = None
        self._port = 1883
        self._keepalive = 60
        self._min_delay = 1.0
        self._max_delay = 30.0
        self._sock = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._connected = False
        self._thread = None
        self._pid = 0
        self._pending_subs = []
        self._last_sent = 0.0

    # ------------------------------------------------------------ config
    def username_pw_set(self, username, password=None):
        self._username = username or ''
        self._password = password or ''

    def reconnect_delay_set(self, min_delay=1, max_delay=120):
        self._min_delay = max(0.05, float(min_delay))
        self._max_delay = max(self._min_delay, float(max_delay))

    def connect_async(self, host, port=1883, keepalive=60):
        self._host = host
        self._port = int(port)
        self._keepalive = int(keepalive)

    def loop_start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name='paho-shim', daemon=True)
        self._thread.start()

    def loop_stop(self):
        self._stop.set()
        if self._sock is not None:
            try:
                self._sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
        if self._thread is not None:
            self._thread.join(timeout=1.0)

    # ------------------------------------------------------------ outgoing
    def _next_pid(self):
        self._pid = (self._pid % 65535) + 1
        return self._pid

    def _send(self, data):
        with self._lock:
            sock = self._sock
            if sock is None or not self._connected:
                return False
            try:
                sock.sendall(data)
                self._last_sent = time.monotonic()
                return True
            except OSError:
                return False

    def subscribe(self, topic, qos=0):
        pid = self._next_pid()
        pkt = bytes([0x82]) + _enc_len(2 + len(_enc_str(topic)) + 1) + \
            struct.pack('!H', pid) + _enc_str(topic) + bytes([int(qos)])
        if not self._send(pkt):
            self._pending_subs.append((topic, int(qos)))
        return pid, 0

    def publish(self, topic, payload='', qos=0, retain=False):
        if isinstance(payload, str):
            payload = payload.encode('utf-8')
        elif payload is None:
            payload = b''
        qos = int(qos)
        pid = self._next_pid() if qos > 0 else 0
        body = _enc_str(topic)
        if qos > 0:
            body += struct.pack('!H', pid)
        body += bytes(payload)
        pkt = bytes([0x30 | ((qos & 3) << 1) | (1 if retain else 0)]) + \
            _enc_len(len(body)) + body
        ok = self._send(pkt)
        return MQTTMessageInfo(0 if ok else 4, pid)

    # ------------------------------------------------------------ loop
    def _connect_once(self):
        sock = socket.create_connection((self._host, self._port), timeout=5.0)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        flags = 0x02 if self.clean_session else 0
        payload = _enc_str(self.client_id)
        if self._username:
            flags |= 0x80
            payload += _enc_str(self._username)
            if self._password:
                flags |= 0x40
                payload += _enc_str(self._password)
        var = _enc_str('MQTT') + bytes([4, flags]) + \
            struct.pack('!H', max(0, self._keepalive))
        pkt = bytes([0x10]) + _enc_len(len(var) + len(payload)) + var + payload
        sock.sendall(pkt)
        sock.settimeout(5.0)
        ptype, _flags, body = self._read_packet(sock)
        if ptype != 2 or len(body) < 2 or body[1] != 0:
            raise ConnectionError('CONNACK failed')
        sock.settimeout(2.0)
        with self._lock:
            self._sock = sock
            self._connected = True
            self._last_sent = time.monotonic()
        pending, self._pending_subs = self._pending_subs, []
        for topic, qos in pending:
            self.subscribe(topic, qos)
        if self.on_connect is not None:
            self.on_connect(self, self.userdata, {}, 0, None)

    @staticmethod
    def _read_packet(sock):
        first = _recv_exact(sock, 1)[0]
        mult, length = 1, 0
        while True:
            b = _recv_exact(sock, 1)[0]
            length += (b & 0x7F) * mult
            if not (b & 0x80):
                break
            mult *= 128
            if mult > 128 ** 4:
                raise ConnectionError('bad remaining length')
        body = _recv_exact(sock, length) if length else b''
        return first >> 4, first & 0x0F, body

    def _read_remaining(self, sock, first_byte):
        mult, length = 1, 0
        while True:
            b = _recv_exact(sock, 1)[0]
            length += (b & 0x7F) * mult
            if not (b & 0x80):
                break
            mult *= 128
        body = _recv_exact(sock, length) if length else b''
        return first_byte >> 4, first_byte & 0x0F, body

    def _handle_packet(self, ptype, flags, body):
        if ptype == 3:  # PUBLISH
            qos = (flags >> 1) & 0x03
            retain = bool(flags & 0x01)
            tlen = struct.unpack('!H', body[:2])[0]
            topic = body[2:2 + tlen].decode('utf-8', 'replace')
            pos = 2 + tlen
            if qos > 0:
                pid = struct.unpack('!H', body[pos:pos + 2])[0]
                pos += 2
                if qos == 1:
                    self._send(bytes([0x40, 0x02]) + struct.pack('!H', pid))
            payload = body[pos:]
            if self.on_message is not None:
                self.on_message(self, self.userdata,
                                MQTTMessage(topic, payload, qos, retain))
        # PUBACK(4)/SUBACK(9)/PINGRESP(13) 无需处理

    def _loop(self):
        delay = self._min_delay
        while not self._stop.is_set():
            if self._host is None:
                time.sleep(0.05)
                continue
            try:
                self._connect_once()
                delay = self._min_delay
                while not self._stop.is_set():
                    sock = self._sock
                    if sock is None:
                        raise ConnectionError('socket gone')
                    r, _, _ = select.select([sock], [], [], 0.5)
                    if r:
                        first = _recv_exact(sock, 1)[0]
                        ptype, flags, body = self._read_remaining(sock, first)
                        self._handle_packet(ptype, flags, body)
                    ka = self._keepalive
                    if ka > 0 and time.monotonic() - self._last_sent > max(5.0, ka * 0.5):
                        self._send(b'\xc0\x00')
            except Exception:
                with self._lock:
                    sock, self._sock = self._sock, None
                    self._connected = False
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass
                if not self._stop.is_set():
                    if self.on_disconnect is not None:
                        try:
                            self.on_disconnect(self, self.userdata, None, 0, None)
                        except Exception:
                            pass
                    self._stop.wait(delay)
                    delay = min(self._max_delay, max(delay * 2, 0.1))
