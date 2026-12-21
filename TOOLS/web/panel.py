#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Cerberus 网页控制面板（HTTP + MQTT 桥，前端在 TOOLS/web/ui/）。

架构
----
    浏览器 --HTTP--> 本进程 --MQTT--> remote_bridge --ROS--> mode_manager / Nav2
    浏览器 <--500ms 轮询 /api/state-- 本进程 <--MQTT-- <prefix>/<device>/telemetry|ack|event

前端是独立的静态前端（`TOOLS/web/ui/`），本文件只做三件事：
  1) 托管静态文件（HTML / CSS / JS / 图标 / manifest / service worker）
  2) 收 MQTT 上行数据，快照成 `/api/state`
  3) 把下行命令包成信封发到 MQTT

为什么不用 Flask / rosbridge
----------------------------
车上已经有 remote_bridge 把 MQTT 命令翻译成 ROS 服务/动作，所以网页只需要
一个 MQTT 客户端 + 一个静态页。多引一个 Web 框架、多开一个 rosbridge 端口，
在只有 8 个小核的板子上都是纯负担；标准库 http.server 足够支撑一个人点按钮。

目录
----
    TOOLS/web/ui/index.html    桌面控制台      -> /
    TOOLS/web/ui/mobile.html   手机单屏遥控    -> /m
    TOOLS/web/ui/assets/*.css  样式
    TOOLS/web/ui/assets/*.js   前端逻辑
    TOOLS/web/ui/sw.js         Service Worker -> /ui/sw.js

用法
----
  # 在本机（或车上）起面板，broker 指向实际 broker
  python3 TOOLS/web/panel.py --host 0.0.0.0 --port 8080 \
      --broker 127.0.0.1 --device cerberus_01

  # 浏览器打开 http://<车IP>:8080        桌面控制台
  #           http://<车IP>:8080/m      手机遥控（可装 PWA）
  # 没配 broker 时页面仍能打开，只是显示"未连接"——便于先验证 UI

安全
----
* 默认只监听 127.0.0.1；要给局域网访问必须显式 --host 0.0.0.0。
* 用 --auth-user/--auth-pass（或环境变量 PANEL_USER/PANEL_PASS）启用
  HTTP Basic Auth。**对外暴露（隧道/端口映射）时必须开**，否则任何人
  拿到 URL 都能开车。密码只应通过环境变量或命令行传，不要写进脚本。
* 急停按钮发的是 safety.estop（会调 /chassis/estop 锁存），不是"发 0 速度"。

远程访问
--------
不依赖 Tailscale 打洞（4G 是 CGNAT，实测只能退到国外 DERP 中继）。
车主动出站连 Cloudflare 边缘即可：

    cloudflared tunnel --url http://127.0.0.1:8080

装 PWA 需要 HTTPS，推荐：
    tailscale serve https / http://127.0.0.1:8080
"""

import argparse
import base64
import hashlib
import hmac
import http.client
import json
import mimetypes
import os
import posixpath
import re
import select
import socket
import struct
import subprocess
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import paho.mqtt.client as mqtt
except ImportError:                     # 允许无 MQTT 时只预览 UI
    mqtt = None

# 命令优先级必须与 remote_bridge.PRIORITY 保持一致：
# 急停 0、人工控制 1、业务命令 2、查询 3。
PRIORITY = {
    'safety.estop': 0,
    'safety.clear_estop': 0,
    'teleop.enable': 1,
    'teleop.cmd': 1,
    'teleop.disable': 1,
    'follow.start': 2,
    'follow.stop': 2,
    'mode.set': 2,
    'nav.cancel': 2,
}

STATE_LOCK = threading.Lock()
STATE = {
    'connected': False,
    'telemetry': {},
    'acks': [],
    'events': [],
    'task_status': {},
    'last_error': '',
}
ACKS = deque(maxlen=20)
EVENTS = deque(maxlen=20)
# 上一条 teleop.cmd 的时刻（monotonic）。见 /api/teleop 的 ensure：
# 只在命令流断过之后才补发 teleop.enable。
TELEOP_LAST = [0.0]

# --------------------------------------------------------------- 探针位置
POSE_CACHE = {'at': 0.0, 'data': None}
POSE_LOCK = threading.Lock()

# --------------------------------------------------------------- 静态目录
UI_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ui')

# --------------------------------------------------------------- 远程升级（OTA）
# 面板本身不直接改 install/，只负责上传/启动/展示状态；真正的停栈、
# 备份、覆盖、健康检查和失败回滚都在 TOOLS/ota/ota_apply.py 里。
WS_ROOT = os.path.abspath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..'))
OTA_ROOT = os.path.join(WS_ROOT, '.ota')
OTA_STATE_FILE = os.path.join(OTA_ROOT, 'state.json')
OTA_INCOMING_DIR = os.path.join(OTA_ROOT, 'incoming')
OTA_LOGS_DIR = os.path.join(OTA_ROOT, 'logs')
OTA_SCRIPT = os.path.abspath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'ota', 'ota_apply.py'))
MAX_OTA_UPLOAD = 512 * 1024 * 1024
OTA_ACTIVE_STATUSES = {
    'queued', 'downloading', 'verifying', 'checking', 'stopping',
    'backing_up', 'applying', 'restarting', 'health_checking',
    'rolling_back', 'restoring',
}

# --------------------------------------------------------------- 固件 OTA
# GD32 固件升级复用 USART2（/dev/ttyS1）；执行器会停整机栈释放串口，
# 完成后恢复。镜像只有 .hex/.bin，体积远小于 ROS2 包。
GD32_OTA_ROOT = os.path.join(OTA_ROOT, 'gd32')
GD32_INCOMING_DIR = os.path.join(GD32_OTA_ROOT, 'incoming')
GD32_STATE_FILE = os.path.join(OTA_ROOT, 'gd32_state.json')
GD32_SCRIPT = os.path.abspath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'ota',
    'gd32_ota_apply.py'))
GD32_SERIAL = '/dev/ttyS1'
MAX_GD32_UPLOAD = 2 * 1024 * 1024
GD32_ACTIVE_STATUSES = {
    'queued', 'checking', 'stopping', 'entering', 'erasing',
    'transferring', 'verifying', 'activating', 'waiting_app',
    'settling', 'restarting', 'health_checking',
}

# ------------------------------------------------------- WebSocket 常量
WS_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'
# 遥控帧只关心最新一帧：握手后客户端 20Hz 推，服务端逐条转发 MQTT。
# 用长连接的原因：走 4G/Tailscale 时单程 100~300ms，HTTP 每帧一个新连接
# 会串行排队，实际只能到 3Hz；而车端看门狗 0.5s，3Hz 已经在边缘。
WS_OP_TEXT = 0x1
WS_OP_CLOSE = 0x8
WS_OP_PING = 0x9
WS_OP_PONG = 0xA


def ws_accept_key(key):
    return base64.b64encode(
        hashlib.sha1((key + WS_GUID).encode('ascii')).digest()).decode('ascii')


def ws_send_frame(sock, payload, opcode=WS_OP_TEXT):
    """发送一帧。payload 为 bytes；不做分片（遥控帧都很小）。"""
    if isinstance(payload, str):
        payload = payload.encode('utf-8')
    n = len(payload)
    if n < 126:
        header = struct.pack('!BB', 0x80 | opcode, n)
    elif n < 65536:
        header = struct.pack('!BBH', 0x80 | opcode, 126, n)
    else:
        header = struct.pack('!BBQ', 0x80 | opcode, 127, n)
    sock.sendall(header + payload)


def ws_recv_exact(sock, n):
    buf = b''
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError('closed')
        buf += chunk
    return buf


def ws_recv_frame(sock):
    """读一帧，返回 (opcode, payload)。处理掩码（客户端必须掩码）。"""
    hdr = ws_recv_exact(sock, 2)
    b1, b2 = hdr[0], hdr[1]
    opcode = b1 & 0x0F
    masked = b2 & 0x80
    ln = b2 & 0x7F
    if ln == 126:
        ln = struct.unpack('!H', ws_recv_exact(sock, 2))[0]
    elif ln == 127:
        ln = struct.unpack('!Q', ws_recv_exact(sock, 8))[0]
    mask = ws_recv_exact(sock, 4) if masked else b''
    data = ws_recv_exact(sock, ln) if ln else b''
    if masked:
        data = bytes(b ^ mask[i % 4] for i, b in enumerate(data))
    return opcode, data


def probe_pose(probe_base, ttl=0.4):
    """取探针 /pose（map 系位姿 + odom 基准），带短缓存。

    不让浏览器直接请求 /probe/pose：那样每 500ms 多一跳代理，探针一抖动
    面板只能回 502，页面就刷一屏错误。这里在面板侧取并缓存 0.4s，
    失败返回 None（页面显示 —），不把错误抛给浏览器。
    """
    now = time.monotonic()
    with POSE_LOCK:
        if POSE_CACHE['data'] is not None and now - POSE_CACHE['at'] < ttl:
            return POSE_CACHE['data']
    data = None
    try:
        with urllib.request.urlopen(probe_base + '/pose', timeout=2.0) as resp:
            data = json.loads(resp.read() or b'{}')
    except Exception:                    # noqa: BLE001 - 探针没起/超时都算"暂时没有"
        data = None
    with POSE_LOCK:
        POSE_CACHE['at'] = now
        POSE_CACHE['data'] = data
    return data


# ------------------------------------------------------------ OTA 状态/检查

def _read_json_file(path):
    try:
        with open(path, 'r', encoding='utf-8') as fh:
            data = json.load(fh)
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def _write_json_file(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + '.tmp-%d' % os.getpid()
    with open(tmp, 'w', encoding='utf-8') as fh:
        json.dump(data, fh, ensure_ascii=False, indent=2)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, path)


def _pid_alive(pid):
    if not isinstance(pid, int) or pid <= 0:
        return False
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    except OSError:
        return False


def _probe_json(probe_base, path, timeout=2.0):
    with urllib.request.urlopen(probe_base.rstrip('/') + path,
                                timeout=timeout) as resp:
        if resp.status != 200:
            raise RuntimeError('HTTP %d' % resp.status)
        return json.loads(resp.read() or b'{}')


def ota_status_snapshot():
    st = _read_json_file(OTA_STATE_FILE)
    status = str(st.get('status') or 'idle')
    pid = st.get('pid')
    active = status in OTA_ACTIVE_STATUSES
    alive = _pid_alive(pid)
    st = dict(st)
    st['status'] = status
    st['running'] = bool(active and alive)
    st['stale_running'] = bool(active and not alive)
    st['updater_script'] = os.path.isfile(OTA_SCRIPT)
    # 最近上传的包，方便网页选择“已上传的包”重新升级
    incoming = []
    try:
        names = sorted(os.listdir(OTA_INCOMING_DIR), reverse=True)[:10]
        for name in names:
            full = os.path.join(OTA_INCOMING_DIR, name)
            if not os.path.isfile(full):
                continue
            stat_info = os.stat(full)
            incoming.append({
                'filename': name,
                'size': stat_info.st_size,
                'mtime': stat_info.st_mtime,
            })
    except OSError:
        pass
    st['incoming'] = incoming
    return st


def gd32_incoming_list():
    images = []
    try:
        names = sorted(os.listdir(GD32_INCOMING_DIR), reverse=True)[:10]
        for name in names:
            full = os.path.join(GD32_INCOMING_DIR, name)
            if not os.path.isfile(full):
                continue
            stat_info = os.stat(full)
            images.append({
                'filename': name,
                'size': stat_info.st_size,
                'mtime': stat_info.st_mtime,
            })
    except OSError:
        pass
    return images


def gd32_ota_status_snapshot():
    st = _read_json_file(GD32_STATE_FILE)
    status = str(st.get('status') or 'idle')
    pid = st.get('pid')
    active = status in GD32_ACTIVE_STATUSES
    alive = _pid_alive(pid)
    st = dict(st)
    st['status'] = status
    st['running'] = bool(active and alive)
    st['stale_running'] = bool(active and not alive)
    st['updater_script'] = os.path.isfile(GD32_SCRIPT)
    st['port'] = GD32_SERIAL
    st['port_present'] = os.path.exists(GD32_SERIAL)
    st['incoming'] = gd32_incoming_list()
    return st


def ota_precheck(probe_base):
    """升级前在面板侧做一次快速安全确认，返回错误字符串；None 表示通过。"""
    try:
        status = _probe_json(probe_base, '/status')
        system = _probe_json(probe_base, '/system')
    except Exception as exc:             # noqa: BLE001
        return '建图探针未连接，无法确认车辆状态：%s' % exc
    if status.get('mapping_running'):
        return '正在建图，先结束建图再升级'
    if status.get('explore'):
        return '正在探索，先停止探索再升级'
    save = status.get('save')
    if isinstance(save, dict) and save.get('running'):
        return '正在保存地图，稍后再升级'
    if system.get('mapping_running'):
        return '正在建图，先结束建图再升级'
    if status.get('stack_active'):
        mode = str(system.get('mode') or '').strip().lower()
        if mode not in ('idle', 'estop'):
            return '当前模式为 %r，请先切到 idle 或急停停放状态再升级' % (
                system.get('mode'),)
    # 遥测只在足够新时参考（避免整机栈已停/陈旧遥测造成误判）
    with STATE_LOCK:
        telemetry = dict(STATE.get('telemetry') or {})
    try:
        ts = float(telemetry.get('ts') or 0)
    except (TypeError, ValueError):
        ts = 0.0
    if ts and time.time() - ts < 5.0:
        if telemetry.get('teleop'):
            return '人工接管中，先松手并结束接管再升级'
        if telemetry.get('active_goal'):
            return '正在执行导航目标，先取消目标再升级'
        tel_mode = str(telemetry.get('mode') or '').strip().lower()
        if tel_mode and tel_mode not in ('idle', 'estop'):
            return '当前模式为 %r，请先切到 idle 或急停停放状态再升级' % (
                telemetry.get('mode'),)
    return None


def sys_snapshot():
    """板子自身的负载/内存/温度。

    panel 就跑在车上，这几个数直接读 /proc 和 thermal，不必为了它们去改
    探针再重编部署一遍 C++。手机建图页要看的是「建图会不会把内存吃爆」
    和「有没有卡住」，这两个都只依赖本机数据。
    """
    out = {'cores': os.cpu_count()}
    try:
        info = {}
        with open('/proc/meminfo', encoding='ascii') as fh:
            for line in fh:
                key, _, rest = line.partition(':')
                info[key] = int(rest.split()[0])
        out['mem_total_mb'] = info.get('MemTotal', 0) // 1024
        # MemAvailable 才是「真正还能用」，MemFree 几乎总是很小
        out['mem_avail_mb'] = info.get('MemAvailable', 0) // 1024
    except (OSError, ValueError, IndexError):
        pass
    try:
        with open('/proc/loadavg', encoding='ascii') as fh:
            out['load1'] = float(fh.read().split()[0])
    except (OSError, ValueError, IndexError):
        pass
    try:
        with open('/sys/class/thermal/thermal_zone0/temp', encoding='ascii') as fh:
            out['temp_c'] = round(int(fh.read().strip()) / 1000.0, 1)
    except (OSError, ValueError):
        pass
    return out


# --------------------------------------------------------------- MQTT 侧

class Bridge:
    """极薄的 MQTT 封装：发命令 + 收状态。回调线程里只改内存，不碰 ROS。"""

    def __init__(self, broker, port, device, prefix, username, password,
                 client_id):
        self.prefix = prefix.strip('/')
        self.device = device
        self.cmd_topic = f'{self.prefix}/{device}/command'
        self.client = None
        if mqtt is None:
            STATE['last_error'] = '未安装 paho-mqtt，无法连接 broker'
            return

        # paho-mqtt 2.0 起必须显式声明回调 API 版本；1.x 没有该枚举
        api = getattr(mqtt, 'CallbackAPIVersion', None)
        if api is not None:
            self.client = mqtt.Client(
                api.VERSION2, client_id=client_id, clean_session=True)
        else:
            self.client = mqtt.Client(client_id=client_id, clean_session=True)
        if username:
            self.client.username_pw_set(username, password)
        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.on_message = self._on_message
        # 断线/启动时 broker 不可达都要能自愈：1s 起指数退避到 30s。
        # 开机时 tailscale0 可能还没分配到 IP，用 connect() 会直接报
        # "Network is unreachable"且此后永不重连（面板永远显示未连接）。
        self.client.reconnect_delay_set(min_delay=1, max_delay=30)
        try:
            self.client.connect_async(broker, port, keepalive=30)
            self.client.loop_start()
        except Exception as exc:      # noqa: BLE001 - 页面要能显示原因
            STATE['last_error'] = f'启动 MQTT 客户端失败：{exc}'

    # ---- 回调 ----
    def _on_connect(self, client, userdata, flags, reason, *args):
        # 1.x 传 int rc，2.x 传 ReasonCode（没有 __int__，不能直接比大小）
        ok = (reason == 0) if isinstance(reason, int) else \
            getattr(reason, 'value', 1) == 0
        with STATE_LOCK:
            STATE['connected'] = ok
            STATE['last_error'] = '' if ok else f'MQTT rc={reason}'
        if ok:
            for suffix in ('telemetry', 'ack', 'event', 'task_status'):
                client.subscribe(f'{self.prefix}/{self.device}/{suffix}', qos=1)

    def _on_disconnect(self, client, userdata, *args):
        with STATE_LOCK:
            STATE['connected'] = False

    def _on_message(self, client, userdata, msg):
        try:
            payload = json.loads(msg.payload.decode('utf-8'))
        except (UnicodeDecodeError, ValueError):
            payload = {'raw': msg.payload[:200].decode('utf-8', 'replace')}
        suffix = msg.topic.rsplit('/', 1)[-1]
        with STATE_LOCK:
            if suffix == 'telemetry':
                STATE['telemetry'] = payload
            elif suffix == 'ack':
                ACKS.appendleft(payload)
            elif suffix == 'event':
                EVENTS.appendleft(payload)
            elif suffix == 'task_status':
                STATE['task_status'] = payload
            STATE['acks'] = list(ACKS)
            STATE['events'] = list(EVENTS)

    # ---- 发送 ----
    def send(self, command_type, payload=None, ttl_ms=3000):
        if self.client is None or not STATE['connected']:
            return False, '未连接 broker', ''
        envelope = {
            'msg_id': str(uuid.uuid4()),
            'ts': time.time(),
            'ttl_ms': ttl_ms,
            'priority': PRIORITY.get(command_type, 2),
            'command_type': command_type,
            'task_id': f'web-{int(time.time()) % 100000}',
            'payload': payload or {},
        }
        # teleop.cmd 20Hz 级别，不给它 ack，避免流量翻倍（与桥的约定一致）
        info = self.client.publish(self.cmd_topic, json.dumps(envelope), qos=1)
        # msg_id 一起返回：前端要按它去 /api/state 里找车端回执，
        # 不能把"发布成功"当成"车端接受"
        return info.rc == 0, '', envelope['msg_id']


# ------------------------------------------------------------------ 静态文件

# 路径 -> 文件（不带前缀的别名）
STATIC_ROUTES = {
    '/': 'index.html',
    '/index.html': 'index.html',
    '/m': 'mobile.html',
    '/m/': 'mobile.html',
    '/m/index.html': 'mobile.html',
    '/m.webmanifest': 'm.webmanifest',
    '/m/manifest.webmanifest': 'm.webmanifest',
}

MIME_OVERRIDE = {
    '.js': 'application/javascript',
    '.mjs': 'application/javascript',
    '.css': 'text/css',
    '.svg': 'image/svg+xml',
    '.webmanifest': 'application/manifest+json',
    '.json': 'application/json',
    '.html': 'text/html',
}


def resolve_static(path):
    """把 URL 路径映射到 ui 目录下的真实文件，越界返回 None。

    允许两类：
      /ui/xxx           -> ui/xxx
      上面的别名表       -> 对应文件
    """
    if path in STATIC_ROUTES:
        rel = STATIC_ROUTES[path]
    elif path.startswith('/ui/'):
        rel = path[len('/ui/'):]
    else:
        return None

    rel = urllib.parse.unquote(rel)
    # 归一化 + 拒绝 .. 穿越（posixpath 保证用 / 分隔）
    rel = posixpath.normpath('/' + rel).lstrip('/')
    if not rel or rel.startswith('..'):
        return None
    full = os.path.normpath(os.path.join(UI_DIR, rel))
    if not full.startswith(os.path.normpath(UI_DIR) + os.sep):
        return None
    if not os.path.isfile(full):
        return None
    return full


def content_type(filename):
    ext = os.path.splitext(filename)[1].lower()
    if ext in MIME_OVERRIDE:
        ctype = MIME_OVERRIDE[ext]
        if ext in ('.js', '.css', '.html'):
            return ctype + '; charset=utf-8'
        return ctype
    guess, _ = mimetypes.guess_type(filename)
    return guess or 'application/octet-stream'


# --------------------------------------------------------------- 版本指纹
# 【为什么必须有】前端是 PWA，Service Worker 和浏览器 HTTP 缓存都会
# 长期保留 JS/CSS。改完前端后用户刷新拿到的仍是旧文件，表现就是
# 「我明明改了，为什么还是老行为」——这个坑在真机上反复出现。
# 服务端在返回 HTML 时给 <script src> / <link href> 追加 ?v=<指纹>，
# 指纹取所有前端资源 mtime 的哈希：文件一改，URL 就变，缓存必然失效。
# 不需要用户清缓存、不需要改 SW 版本号。
_VER_CACHE = {'key': None, 'value': '0'}


def ui_version():
    """ui 目录下所有 .js/.css/.html 的 mtime+size 哈希（进程内缓存）。"""
    parts = []
    for root, _dirs, files in os.walk(UI_DIR):
        for name in sorted(files):
            if not name.endswith(('.js', '.css', '.html', '.webmanifest')):
                continue
            full = os.path.join(root, name)
            try:
                st = os.stat(full)
            except OSError:
                continue
            parts.append('%s:%d:%d' % (name, st.st_mtime_ns, st.st_size))
    key = '|'.join(parts)
    if _VER_CACHE['key'] != key:
        _VER_CACHE['key'] = key
        _VER_CACHE['value'] = hashlib.sha1(
            key.encode('utf-8')).hexdigest()[:10]
    return _VER_CACHE['value']


# 只给站内资源加版本号：外链、data:、已带查询串的不动
_ASSET_RE = re.compile(
    r'(?P<attr>\b(?:src|href)=")(?P<url>/ui/[^"]+?\.(?:js|css))(?P<q>\?[^"]*)?(?=")')


def stamp_html(html):
    """给 HTML 里的本地 js/css 引用追加 ?v=<指纹>。"""
    ver = ui_version()

    def repl(m):
        return '%s%s?v=%s' % (m.group('attr'), m.group('url'), ver)

    return _ASSET_RE.sub(repl, html)


class Handler(BaseHTTPRequestHandler):
    bridge = None
    probe_base = 'http://127.0.0.1:8095'
    # 【必须】默认是 HTTP/1.0，每个响应后关连接。浏览器每 500ms 轮询一次，
    # 每次都要重开 TCP；实测这条链路上新建连接要 ~1s（SYN 重传），
    # 于是页面每帧 2~3s，看起来像"网页死了"，遥控命令也赶不上 0.5s 看门狗。
    # 改 1.1 + Content-Length（_send 已带）就能复用连接，退回几十毫秒。
    protocol_version = 'HTTP/1.1'

    # 关闭 Nagle：小包（遥控帧 ~60 字节）必须立刻发。
    # 默认 Nagle 会攒一会儿等更多数据，在 100~300ms 的链路上
    # 等于给每条遥控命令再叠加一个 RTT。这会直接体现在手感上。
    disable_nagle_algorithm = True

    def setup(self):
        super().setup()
        try:
            self.connection.setsockopt(socket.IPPROTO_TCP,
                                       socket.TCP_NODELAY, 1)
        except OSError:
            pass

    def log_message(self, fmt, *args):      # 静音默认访问日志
        return

    # ------------------------------------------------------------ 鉴权
    def _check_auth(self):
        """校验 HTTP Basic Auth。未配置凭据时直接放行（保持本机开发便利）。

        返回 True 表示已通过（或不需要鉴权）；返回 False 时本方法已经
        发出 401，调用方应直接 return，不要再写响应。
        """
        need_user = getattr(Handler, 'auth_user', '')
        if not need_user:
            return True
        header = self.headers.get('Authorization') or ''
        if header.startswith('Basic '):
            try:
                raw = base64.b64decode(header[6:].strip()).decode('utf-8')
                user, _, pwd = raw.partition(':')
            except Exception:
                user = pwd = ''
            # 定长时间比较，避免用户名/密码逐字符试探
            if (hmac.compare_digest(user, need_user)
                    and hmac.compare_digest(pwd, Handler.auth_pass or '')):
                return True
        self.send_response(401)
        self.send_header('WWW-Authenticate',
                         'Basic realm="Cerberus Panel", charset="UTF-8"')
        body = b'{"ok":false,"message":"unauthorized"}'
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)
        return False

    # ------------------------------------------------------------ 静态
    def _serve_static(self):
        path = self.path.split('?', 1)[0]
        full = resolve_static(path)
        if full is None:
            if path.startswith('/ui/'):
                self._send(404, '{"ok":false,"message":"not found"}')
                return
            # 未知路径回落桌面页（前端没有 history 路由，但书签可能带尾巴）
            full = resolve_static('/')
            if full is None:
                self._send(404, '{"ok":false,"message":"ui 目录缺失"}')
                return
        self._send_file(full)

    def _send_file(self, full):
        try:
            with open(full, 'rb') as fh:
                data = fh.read()
        except OSError as exc:              # noqa: BLE001
            self._send(500, json.dumps({'ok': False, 'message': str(exc)}))
            return

        ext = os.path.splitext(full)[1].lower()
        # HTML 要注入资源版本号，所以按文本处理
        if ext == '.html':
            try:
                text = data.decode('utf-8')
            except UnicodeDecodeError:
                text = None
            if text is not None:
                data = stamp_html(text).encode('utf-8')

        self.send_response(200)
        self.send_header('Content-Type', content_type(full))
        self.send_header('Content-Length', str(len(data)))
        # 带 ?v= 指纹的资源可以放心长缓存；HTML 本身必须每次校验，
        # 否则指纹更新了页面却拿不到新 HTML。
        qs = urllib.parse.urlparse(self.path).query
        if ext in ('.js', '.css') and 'v=' in qs:
            self.send_header('Cache-Control', 'public, max-age=31536000, immutable')
        else:
            self.send_header('Cache-Control', 'no-cache')
        self.send_header('X-Content-Type-Options', 'nosniff')
        # Service Worker 放在 /ui/sw.js，但需要接管整站 scope '/'。
        # 默认最大 scope 是脚本所在目录（/ui/），不给这个头注册会失败：
        #   "The path of the provided scope ('/') is not under the
        #    max scope allowed ('/ui/')"
        if os.path.basename(full) == 'sw.js':
            self.send_header('Service-Worker-Allowed', '/')
        self.end_headers()
        self.wfile.write(data)

    # ------------------------------------------------------------ 探针反代
    def _proxy(self, method, body=None):
        """把 /probe/<path> 原样转发给车上 ros_probe，回灌响应。

        浏览器同源访问 panel，panel 再走本机 HTTP 到探针；这样探针只监听
        127.0.0.1、不暴露到局域网，也没有 CORS 问题。探针不在时返回 502。
        """
        path = self.path[len('/probe'):]
        url = self.probe_base + (path or '/')
        req = urllib.request.Request(url, data=body, method=method)
        if body is not None:
            req.add_header('Content-Type', 'application/json')
        try:
            with urllib.request.urlopen(req, timeout=90) as resp:
                data = resp.read()
                self._send(resp.status, data, resp.headers.get(
                    'Content-Type', 'application/json'))
        except urllib.error.HTTPError as exc:
            self._send(exc.code, exc.read(), exc.headers.get(
                'Content-Type', 'application/json'))
        except Exception as exc:            # noqa: BLE001
            self._send(502, json.dumps(
                {'ok': False, 'message': '建图探针未连接：%s' % exc}))

    def _proxy_video(self):
        """同源反代 MJPEG：面板 /cam -> 本机 mjpeg_relay（C++，:8090/stream）。

        手机用 `tailscale serve` 走 HTTPS 装 PWA 时，https 页面直接 fetch
        http://…:8090 会被浏览器当混合内容拦掉（表现就是永远黑屏）。
        经面板反代后 http / https、局域网 / 4G 都只有一个端口。

        【带宽控制】视频是这条链路上唯一的大流量源。实测 Tailscale 上
        480x360@12fps 就能把 RTT 从 ~100ms 推到 ~200ms，遥控明显发卡。
        这里做两件事：
          1) 用 SOL_SOCKET 的发送缓冲压小，避免面板侧攒一大堆帧；
          2) 每条连接只发「最新」一帧（上游 mjpeg_relay 已经这么做了），
             这里只是保证不额外排队。
        真正的优先级问题只能在链路层解决（见 README 的 QoS 建议）。
        """
        parts = self.path.split('?', 1)
        url = 'http://127.0.0.1:8090/stream' + (
            '?' + parts[1] if len(parts) > 1 else '')
        try:
            upstream = urllib.request.urlopen(url, timeout=10)
        except Exception as exc:        # noqa: BLE001
            self._send(502, json.dumps(
                {'ok': False, 'message': '视频服务未连接：%s' % exc}))
            return
        self.send_response(200)
        self.send_header('Content-Type', upstream.headers.get(
            'Content-Type', 'multipart/x-mixed-replace; boundary=ffmpeg'))
        self.send_header('Cache-Control', 'no-store')
        # 不定长流：靠关闭连接表示结束，不能让 HTTP/1.1 复用
        self.send_header('Connection', 'close')
        self.end_headers()
        self.close_connection = True
        try:
            while True:
                # 必须用 read1：read(n) 会一直等到凑满 n 字节或连接关闭，
                # 小帧流（一帧 20KB）会被压到十几秒才吐出去，前端就是黑屏。
                chunk = upstream.read1(65536)
                if not chunk:
                    break
                self.wfile.write(chunk)
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError,
                http.client.IncompleteRead, http.client.HTTPException,
                TimeoutError, OSError, ValueError):
            # MJPEG 上游是「一条连接一直流」，任何一方先走都会在 chunk 中间断开：
            #   IncompleteRead  —— 上游关连接时正好卡在 chunk 头，read1 内部抛
            #   ConnectionReset —— 手机切后台/切网
            #   BrokenPipe      —— 浏览器已经关掉，还在往里写
            # 这些都是正常断流，不是错误。
            pass
        finally:
            try:
                upstream.close()
            except Exception:           # noqa: BLE001
                pass

    def _send(self, code, body, ctype='application/json'):
        data = body.encode('utf-8') if isinstance(body, str) else body
        # 反代探针时 ctype 可能已经带 charset，别重复拼
        if 'charset' not in ctype and (ctype.startswith('text/')
                                       or ctype.startswith('application/json')):
            ctype += '; charset=utf-8'
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    # ------------------------------------------------------------ OTA 上传/启动
    def _ota_upload(self):
        """接收浏览器/curl 上传的 tar.gz，边收边写盘并算 sha256。

        不走 JSON body：几十 MB 的包不能一次性读进内存。
        """
        if not self._check_auth():
            return
        qs = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
        name = (qs.get('filename') or [''])[0] or \
            self.headers.get('X-Filename', '') or 'cerberus-upload.tar.gz'
        name = os.path.basename(str(name)).strip().replace(' ', '_')
        name = ''.join(c for c in name if c.isalnum() or c in '._-+')
        if not name:
            name = 'cerberus-upload.tar.gz'
        if not name.endswith(('.tar.gz', '.tgz', '.tar')):
            name += '.tar.gz'
        try:
            length = int(self.headers.get('Content-Length') or 0)
        except ValueError:
            length = 0
        if length <= 0:
            self._send(411, json.dumps(
                {'ok': False, 'message': '缺少 Content-Length'}))
            return
        if length > MAX_OTA_UPLOAD:
            self._send(413, json.dumps(
                {'ok': False, 'message': '升级包过大（上限 %d MiB）' %
                 (MAX_OTA_UPLOAD // 1048576)}))
            return
        os.makedirs(OTA_INCOMING_DIR, exist_ok=True)
        stored = 'upload-%s-%s' % (time.strftime('%Y%m%d-%H%M%S'), name)
        full = os.path.join(OTA_INCOMING_DIR, stored)
        tmp = full + '.part'
        h = hashlib.sha256()
        left = length
        try:
            with open(tmp, 'wb') as fh:
                while left > 0:
                    chunk = self.rfile.read(min(1024 * 1024, left))
                    if not chunk:
                        raise IOError('连接提前断开')
                    fh.write(chunk)
                    h.update(chunk)
                    left -= len(chunk)
            os.replace(tmp, full)
        except Exception as exc:         # noqa: BLE001
            try:
                os.unlink(tmp)
            except OSError:
                pass
            self._send(500, json.dumps(
                {'ok': False, 'message': '上传失败：%s' % exc}))
            return
        digest = h.hexdigest()
        self._send(200, json.dumps({
            'ok': True,
            'filename': stored,
            'size': length,
            'sha256': digest,
            'message': '升级包上传完成',
        }, ensure_ascii=False))

    def _ota_start(self, body):
        archive = str(body.get('archive') or '').strip()
        url = str(body.get('url') or '').strip()
        sha = str(body.get('sha256') or '').strip()
        if not archive and not url:
            self._send(400, json.dumps(
                {'ok': False, 'message': '需要 archive 或 url'}))
            return
        if not os.path.isfile(OTA_SCRIPT):
            self._send(500, json.dumps(
                {'ok': False, 'message': '缺少升级执行器：%s' % OTA_SCRIPT}))
            return
        cur = ota_status_snapshot()
        if cur.get('running'):
            self._send(409, json.dumps(
                {'ok': False, 'message': '已有升级任务在运行'}))
            return
        if cur.get('stale_running'):
            self._send(409, json.dumps(
                {'ok': False, 'message': '检测到上次升级进程已退出，状态异常，先排查 .ota/state.json'}))
            return
        if archive:
            archive = os.path.basename(archive)
            full = os.path.join(OTA_INCOMING_DIR, archive)
            if not os.path.isfile(full):
                self._send(404, json.dumps(
                    {'ok': False, 'message': '找不到已上传升级包：%s' % archive}))
                return
        else:
            parsed = urllib.parse.urlparse(url)
            if parsed.scheme not in ('http', 'https'):
                self._send(400, json.dumps(
                    {'ok': False, 'message': 'url 只允许 http/https'}))
                return
        err = ota_precheck(self.probe_base)
        if err:
            self._send(409, json.dumps(
                {'ok': False, 'message': err}, ensure_ascii=False))
            return
        os.makedirs(OTA_LOGS_DIR, exist_ok=True)
        log_path = os.path.join(
            OTA_LOGS_DIR, 'ota-%s.log' % time.strftime('%Y%m%d-%H%M%S'))
        cmd = [
            '/usr/bin/python3', OTA_SCRIPT,
            '--ws-root', WS_ROOT,
            '--probe', self.probe_base,
            '--log-file', log_path,
        ]
        if archive:
            cmd += ['--archive', archive]
        if url:
            cmd += ['--url', url]
        if sha:
            cmd += ['--sha256', sha]
        env = dict(os.environ)
        env.setdefault('HOME', '/root')
        try:
            with open(log_path, 'ab') as lf:
                proc = subprocess.Popen(
                    cmd, stdin=subprocess.DEVNULL, stdout=lf,
                    stderr=subprocess.STDOUT, start_new_session=True,
                    close_fds=True, cwd=WS_ROOT, env=env)
        except Exception as exc:         # noqa: BLE001
            self._send(500, json.dumps(
                {'ok': False, 'message': '启动升级进程失败：%s' % exc}))
            return
        self._send(200, json.dumps({
            'ok': True,
            'pid': proc.pid,
            'message': '升级任务已启动',
            'log_file': log_path,
        }, ensure_ascii=False))

    # ------------------------------------------------------ 固件 OTA 上传/启动
    def _gd32_ota_upload(self):
        """接收 .hex/.bin 固件镜像（体积小，边收边写盘并算 sha256）。"""
        if not self._check_auth():
            return
        qs = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
        name = (qs.get('filename') or [''])[0] or \
            self.headers.get('X-Filename', '') or 'boot.hex'
        name = os.path.basename(str(name)).strip().replace(' ', '_')
        name = ''.join(c for c in name if c.isalnum() or c in '._-+')
        if not name:
            name = 'boot.hex'
        if not name.lower().endswith(('.hex', '.bin')):
            self._send(400, json.dumps(
                {'ok': False, 'message': '只支持 .hex / .bin 固件镜像'}))
            return
        try:
            length = int(self.headers.get('Content-Length') or 0)
        except ValueError:
            length = 0
        if length <= 0:
            self._send(411, json.dumps(
                {'ok': False, 'message': '缺少 Content-Length'}))
            return
        if length > MAX_GD32_UPLOAD:
            self._send(413, json.dumps(
                {'ok': False, 'message': '固件镜像过大（上限 %d MiB）' %
                 (MAX_GD32_UPLOAD // 1048576)}))
            return
        os.makedirs(GD32_INCOMING_DIR, exist_ok=True)
        stored = 'gd32-%s-%s' % (time.strftime('%Y%m%d-%H%M%S'), name)
        full = os.path.join(GD32_INCOMING_DIR, stored)
        tmp = full + '.part'
        h = hashlib.sha256()
        left = length
        try:
            with open(tmp, 'wb') as fh:
                while left > 0:
                    chunk = self.rfile.read(min(1024 * 1024, left))
                    if not chunk:
                        raise IOError('连接提前断开')
                    fh.write(chunk)
                    h.update(chunk)
                    left -= len(chunk)
            os.replace(tmp, full)
        except Exception as exc:         # noqa: BLE001
            try:
                os.unlink(tmp)
            except OSError:
                pass
            self._send(500, json.dumps(
                {'ok': False, 'message': '上传失败：%s' % exc}))
            return
        self._send(200, json.dumps({
            'ok': True,
            'filename': stored,
            'size': length,
            'sha256': h.hexdigest(),
            'message': '固件镜像上传完成',
        }, ensure_ascii=False))

    def _gd32_ota_start(self, body):
        image = str(body.get('image') or body.get('archive') or '').strip()
        slot = str(body.get('slot') or 'auto').strip().lower()
        if not image:
            self._send(400, json.dumps(
                {'ok': False, 'message': '需要 image'}))
            return
        if slot not in ('auto', 'a', 'b'):
            self._send(400, json.dumps(
                {'ok': False, 'message': 'slot 只能是 auto/A/B'}))
            return
        if not os.path.isfile(GD32_SCRIPT):
            self._send(500, json.dumps(
                {'ok': False, 'message': '缺少固件升级执行器：%s' % GD32_SCRIPT}))
            return
        cur = gd32_ota_status_snapshot()
        if cur.get('running'):
            self._send(409, json.dumps(
                {'ok': False, 'message': '已有固件升级任务在运行'}))
            return
        if cur.get('stale_running'):
            self._send(409, json.dumps(
                {'ok': False, 'message': '检测到上次固件升级进程已退出，状态异常，先排查 .ota/gd32_state.json'}))
            return
        if ota_status_snapshot().get('running'):
            self._send(409, json.dumps(
                {'ok': False, 'message': 'ROS2 升级任务正在运行，稍后再升级固件'}))
            return
        if not os.path.exists(GD32_SERIAL):
            self._send(500, json.dumps(
                {'ok': False, 'message': '找不到底盘串口：%s' % GD32_SERIAL}))
            return
        image = os.path.basename(image)
        full = os.path.join(GD32_INCOMING_DIR, image)
        if not os.path.isfile(full):
            self._send(404, json.dumps(
                {'ok': False, 'message': '找不到已上传固件：%s' % image}))
            return
        err = ota_precheck(self.probe_base)
        if err:
            self._send(409, json.dumps(
                {'ok': False, 'message': err}, ensure_ascii=False))
            return
        os.makedirs(OTA_LOGS_DIR, exist_ok=True)
        log_path = os.path.join(
            OTA_LOGS_DIR, 'gd32-ota-%s.log' % time.strftime('%Y%m%d-%H%M%S'))
        cmd = [
            '/usr/bin/python3', GD32_SCRIPT,
            '--ws-root', WS_ROOT,
            '--probe', self.probe_base,
            '--port', GD32_SERIAL,
            '--image', image,
            '--slot', 'auto' if slot == 'auto' else slot.upper(),
            '--log-file', log_path,
        ]
        try:
            version = int(body.get('version') or 0)
        except (TypeError, ValueError):
            version = 0
        if version:
            cmd += ['--version', str(version)]
        env = dict(os.environ)
        env.setdefault('HOME', '/root')
        try:
            with open(log_path, 'ab') as lf:
                proc = subprocess.Popen(
                    cmd, stdin=subprocess.DEVNULL, stdout=lf,
                    stderr=subprocess.STDOUT, start_new_session=True,
                    close_fds=True, cwd=WS_ROOT, env=env)
        except Exception as exc:         # noqa: BLE001
            self._send(500, json.dumps(
                {'ok': False, 'message': '启动固件升级进程失败：%s' % exc}))
            return
        self._send(200, json.dumps({
            'ok': True,
            'pid': proc.pid,
            'message': '固件升级任务已启动',
            'log_file': log_path,
        }, ensure_ascii=False))

    # --------------------------------------------------------- WebSocket
    def _ws_teleop(self):
        """遥控专用 WebSocket，消除 HTTP 每帧一个新连接的往返开销。

        协议：
          C->S  {"vx":0.18,"wz":0.0,"ensure":true}   或 {"type":"disable"}
          S->C  {"ok":true}（可选；只在出错时回 {"ok":false,"message":...}）

        为什么要长连接：单程 100~300ms 的链路上，HTTP 每帧都要
        TCP/HTTP 往返 + 串行 await，实测只能 3Hz；改成一条连接后
        客户端 20Hz 推，服务端只做 publish，能跟上车端 0.5s 看门狗。

        鉴权已在 do_GET 的 _check_auth 里做过（浏览器会给 WS 请求带
        Basic Auth 头）。
        """
        key = self.headers.get('Sec-WebSocket-Key')
        upgrade = (self.headers.get('Upgrade') or '').lower()
        if not key or upgrade != 'websocket':
            self._send(400, '{"ok":false,"message":"need websocket upgrade"}')
            return

        # 走原始 socket：BaseHTTPRequestHandler 的 rfile/wfile 是有缓冲的
        # 文件对象，混用会吞掉帧数据。
        sock = self.connection
        resp = (
            'HTTP/1.1 101 Switching Protocols\r\n'
            'Upgrade: websocket\r\n'
            'Connection: Upgrade\r\n'
            'Sec-WebSocket-Accept: ' + ws_accept_key(key.strip()) + '\r\n'
            '\r\n'
        )
        try:
            sock.sendall(resp.encode('ascii'))
        except OSError:
            return
        # 握手后这条连接归本函数所有，绝不能再让 http.server 复用/关闭它
        self.close_connection = True

        sock.settimeout(30.0)
        last_cmd_at = 0.0
        tel_acked = False
        try:
            while True:
                opcode, data = ws_recv_frame(sock)
                if opcode == WS_OP_CLOSE:
                    try:
                        ws_send_frame(sock, b'', WS_OP_CLOSE)
                    except OSError:
                        pass
                    break
                if opcode == WS_OP_PING:
                    ws_send_frame(sock, data, WS_OP_PONG)
                    continue
                if opcode != WS_OP_TEXT:
                    continue

                try:
                    msg = json.loads(data.decode('utf-8'))
                except (UnicodeDecodeError, ValueError):
                    ws_send_frame(sock, '{"ok":false,"message":"bad json"}')
                    continue
                if not isinstance(msg, dict):
                    continue

                kind = msg.get('type')
                if kind == 'disable':
                    TELEOP_LAST[0] = 0.0
                    ok, err, _ = self.bridge.send('teleop.disable', {},
                                                  ttl_ms=1500)
                    if not ok:
                        ws_send_frame(sock, json.dumps(
                            {'ok': False, 'message': err or '未连接 broker'}))
                    continue
                if kind == 'enable':
                    ok, err, _ = self.bridge.send('teleop.enable', {},
                                                  ttl_ms=1500)
                    if ok:
                        last_cmd_at = time.monotonic()
                    else:
                        ws_send_frame(sock, json.dumps(
                            {'ok': False, 'message': err or '未连接 broker'}))
                    continue

                # 普通速度帧
                try:
                    vx = float(msg.get('vx', 0.0))
                    wz = float(msg.get('wz', 0.0))
                except (TypeError, ValueError):
                    continue
                now_m = time.monotonic()
                if msg.get('ensure'):
                    # 同一条 MQTT 连接里有序列保证：enable 先入队。
                    # 与 /api/teleop 的 0.35s 去抖一致。
                    if now_m - TELEOP_LAST[0] > 0.35:
                        self.bridge.send('teleop.enable', {}, ttl_ms=1500)
                    TELEOP_LAST[0] = now_m
                ok, err, _ = self.bridge.send(
                    'teleop.cmd', {'vx': vx, 'wz': wz}, ttl_ms=1500)
                if ok:
                    last_cmd_at = now_m
                    if not tel_acked:
                        tel_acked = True
                        ws_send_frame(sock, '{"ok":true,"live":true}')
                else:
                    ws_send_frame(sock, json.dumps(
                        {'ok': False, 'message': err or '未连接 broker'}))
        except (ConnectionError, OSError, socket.timeout, struct.error):
            pass
        finally:
            # 连接断了必须主动停：否则 last 一帧速度会一直被底盘执行到
            # 看门狗超时（0.5s），车会「多走一步」。这里直接发一帧 0 +
            # disable，把尾巴收干净。
            if last_cmd_at > 0.0:
                try:
                    self.bridge.send('teleop.cmd', {'vx': 0.0, 'wz': 0.0},
                                     ttl_ms=1500)
                    self.bridge.send('teleop.disable', {}, ttl_ms=1500)
                    TELEOP_LAST[0] = 0.0
                except Exception:       # noqa: BLE001
                    pass
            try:
                sock.close()
            except OSError:
                pass

    def do_GET(self):                        # noqa: N802 - BaseHTTPRequestHandler 约定
        if not self._check_auth():
            return
        path = self.path.split('?', 1)[0]
        if path == '/ws/teleop':
            self._ws_teleop()
        elif path.startswith('/cam'):
            self._proxy_video()
        elif path.startswith('/api/state'):
            with STATE_LOCK:
                snapshot = json.loads(json.dumps(STATE, default=str))
            # 位姿由面板侧代取（见 probe_pose 注释），取不到就是 None
            snapshot['pose'] = probe_pose(self.probe_base)
            self._send(200, json.dumps(snapshot))
        elif path.startswith('/api/sys'):
            snap = sys_snapshot()
            snap['ota'] = {k: ota_status_snapshot().get(k)
                           for k in ('status', 'current_version',
                                     'running', 'stale_running')}
            snap['gd32_ota'] = {k: gd32_ota_status_snapshot().get(k)
                                for k in ('status', 'current_slot',
                                          'current_version', 'new_slot',
                                          'new_version', 'new_confirmed',
                                          'running', 'stale_running')}
            self._send(200, json.dumps(snap))
        elif path in ('/api/ota', '/api/ota/status'):
            self._send(200, json.dumps(
                ota_status_snapshot(), ensure_ascii=False))
        elif path in ('/api/ota/gd32', '/api/ota/gd32/status'):
            self._send(200, json.dumps(
                gd32_ota_status_snapshot(), ensure_ascii=False))
        elif path.startswith('/probe'):
            self._proxy('GET')
        else:
            self._serve_static()

    def do_POST(self):                       # noqa: N802
        if not self._check_auth():
            return
        path = self.path.split('?', 1)[0]
        if path == '/api/ota/upload':
            self._ota_upload()
            return
        if path == '/api/ota/gd32/upload':
            self._gd32_ota_upload()
            return
        length = int(self.headers.get('Content-Length') or 0)
        raw = self.rfile.read(length) if length else b'{}'
        if path.startswith('/probe'):
            self._proxy('POST', raw)
            return
        try:
            body = json.loads(raw or b'{}')
        except ValueError:
            self._send(400, '{"ok":false,"message":"bad json"}')
            return
        if path == '/api/ota/start':
            self._ota_start(body)
            return
        if path in ('/api/ota/gd32/start', '/api/ota/gd32'):
            self._gd32_ota_start(body)
            return

        msg_id = ''
        if path == '/api/teleop':
            vx = float(body.get('vx', 0.0))
            wz = float(body.get('wz', 0.0))
            # ensure：同一条 MQTT 连接里先发 teleop.enable 再发 teleop.cmd。
            # 不能拆成两次 HTTP（浏览器先 enable 再 cmd）：那样两次请求之间隔
            # 一个网络往返，链路一慢就超过车端 0.5s 的 teleop 看门狗，
            # 第一帧到达时接管已失效 → 永远 NEED_ENABLE，遥控按了没反应。
            # 同一连接顺序发布则由 MQTT 保证 enable 一定先被处理。
            if body.get('ensure'):
                now_m = time.monotonic()
                # 只在"距上一条命令已超过 0.35s"时补发 enable：
                # 按住键时命令 10Hz 连续到达，整段只补一次，不刷屏；
                # 松手停顿后再按，间隔已超阈值，会重新补发。
                if now_m - TELEOP_LAST[0] > 0.35:
                    self.bridge.send('teleop.enable', {}, ttl_ms=1500)
                TELEOP_LAST[0] = now_m
            ok, msg, msg_id = self.bridge.send(
                'teleop.cmd', {'vx': vx, 'wz': wz}, ttl_ms=1500)
        elif path == '/api/command':
            ctype = str(body.get('command_type', '')).strip()
            if not ctype:
                self._send(400, '{"ok":false,"message":"缺少 command_type"}')
                return
            ok, msg, msg_id = self.bridge.send(ctype, body.get('payload') or {})
            # 主动结束接管后清掉"已补发 enable"的标记，下一次按键立刻重新补发，
            # 不会因为 0.35s 去抖窗口把第一帧判成 NEED_ENABLE
            if ctype == 'teleop.disable':
                TELEOP_LAST[0] = 0.0
        else:
            self._send(404, '{"ok":false,"message":"not found"}')
            return

        self._send(200 if ok else 503,
                   json.dumps({'ok': ok, 'message': msg, 'msg_id': msg_id}))


def main():
    parser = argparse.ArgumentParser(description='Cerberus 网页控制面板')
    parser.add_argument('--host', default='127.0.0.1',
                        help='监听地址；要给局域网访问设 0.0.0.0')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--broker', default=os.environ.get('MQTT_HOST', '127.0.0.1'))
    parser.add_argument('--broker-port', type=int,
                        default=int(os.environ.get('MQTT_PORT', '1883')))
    parser.add_argument('--device', default=os.environ.get('DEVICE_ID', 'cerberus_01'))
    parser.add_argument('--prefix', default=os.environ.get('MQTT_PREFIX', 'cerberus'))
    parser.add_argument('--username', default=os.environ.get('MQTT_USER', ''))
    parser.add_argument('--password', default=os.environ.get('MQTT_PASS', ''))
    parser.add_argument('--client-id', default=f'cerberus-web-{os.getpid()}')
    parser.add_argument('--probe', default='http://127.0.0.1:8095',
                        help='ros_probe 地址；建图/地图/系统清单经此反代。'
                             '探针没起时这几张卡片显示"未连接"，其余功能不受影响')
    parser.add_argument('--auth-user', default=os.environ.get('PANEL_USER', ''),
                        help='HTTP Basic Auth 用户名；留空 = 不鉴权。'
                             '对外暴露（隧道/端口映射）时必须设置')
    parser.add_argument('--auth-pass', default=os.environ.get('PANEL_PASS', ''),
                        help='HTTP Basic Auth 密码；建议用 PANEL_PASS 环境变量传')
    args = parser.parse_args()

    if args.auth_user and not args.auth_pass:
        parser.error('设置了 --auth-user 却没有 --auth-pass/PANEL_PASS')

    if not os.path.isdir(UI_DIR):
        parser.error(f'找不到前端目录：{UI_DIR}\n'
                     f'请确认 TOOLS/web/ui/ 与 panel.py 一起部署')

    Handler.probe_base = args.probe.rstrip('/')
    Handler.auth_user = args.auth_user
    Handler.auth_pass = args.auth_pass
    Handler.bridge = Bridge(args.broker, args.broker_port, args.device,
                            args.prefix, args.username, args.password,
                            args.client_id)
    # backlog 默认 5：浏览器轮询+地图+视频同时开连接时 SYN 会被丢，
    # 触发 1s 重传，表现就是页面一顿一顿、偶尔 502。
    ThreadingHTTPServer.request_queue_size = 128
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    auth_note = (f'，已启用 Basic Auth（用户 {args.auth_user}）'
                 if args.auth_user else '，未启用鉴权')
    print(f'面板已启动：http://{args.host}:{args.port}  '
          f'(broker {args.broker}:{args.broker_port}, device {args.device})'
          f'{auth_note}')
    print(f'  桌面控制台  http://{args.host}:{args.port}/')
    print(f'  手机遥控    http://{args.host}:{args.port}/m')
    print(f'  前端目录    {UI_DIR}')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if Handler.bridge.client is not None:
            Handler.bridge.client.loop_stop()


if __name__ == '__main__':
    main()