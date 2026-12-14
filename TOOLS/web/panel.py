#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Cerberus 网页控制面板（单文件，只依赖 paho-mqtt）。

为什么不用 Flask / rosbridge
----------------------------
车上已经有 remote_bridge 把 MQTT 命令翻译成 ROS 服务/动作，所以网页只需要
一个 MQTT 客户端 + 一个静态页。多引一个 Web 框架、多开一个 rosbridge 端口，
在只有 8 个小核的板子上都是纯负担；标准库 http.server 足够支撑一个人点按钮。

链路
----
    浏览器 --HTTP--> 本进程 --MQTT--> remote_bridge --ROS--> mode_manager / Nav2
    浏览器 <--SSE/轮询-- 本进程 <--MQTT-- <prefix>/<device>/telemetry|ack|event

用法
----
  # 在本机（或车上）起面板，broker 指向实际 broker
  python3 TOOLS/web/panel.py --host 0.0.0.0 --port 8080 \
      --broker 127.0.0.1 --device cerberus_01

  # 浏览器打开 http://<车IP>:8080
  # 没配 broker 时页面仍能打开，只是显示"未连接"——便于先验证 UI

手机端
------
  同一端口另开单屏遥控页：http://<车IP>:8080/m
  只有四件事：视频、摇杆（拖动走、松手停）、急停、整机没起时的一键起栈。
  安装成 PWA（全屏、常亮）需要 HTTPS，推荐：
      tailscale serve https / http://127.0.0.1:8080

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

拿到 trycloudflare.com 的 URL 后，手机/任何网络打开即可，配合上面的
Basic Auth 使用。
"""

import argparse
import base64
import hmac
import http.client
import json
import os
import threading
import time
import urllib.error
import urllib.request
import uuid
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import paho.mqtt.client as mqtt
except ImportError:  # 允许无 MQTT 时只预览 UI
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
        # “Network is unreachable”且此后永不重连（面板永远显示未连接）。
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


# ------------------------------------------------------------------ HTTP 侧

PAGE = """<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Cerberus 控制台</title>
<style>
 :root{--bg:#0c0e13;--card:#161b24;--card2:#1c2230;--fg:#e6e9ef;--dim:#8b93a7;
  --ok:#3fb950;--bad:#f85149;--warn:#d29922;--accent:#4c8dff;--line:#252c3d;
  --shadow:0 4px 16px rgba(0,0,0,.35)}
 *{box-sizing:border-box} body{margin:0;font:15px/1.5 system-ui,-apple-system,"Segoe UI",sans-serif;
  background:radial-gradient(1200px 600px at 70% -10%,#141a26,var(--bg));color:var(--fg);
  -webkit-font-smoothing:antialiased}
 header{display:flex;align-items:center;gap:12px;padding:14px 20px;border-bottom:1px solid var(--line);
  position:sticky;top:0;background:rgba(12,14,19,.85);backdrop-filter:blur(8px);z-index:5}
 header b{font-size:17px;letter-spacing:.02em}
 #dot{width:11px;height:11px;border-radius:50%;background:var(--bad);box-shadow:0 0 8px currentColor;
  transition:background .2s}
 #dot.ok{background:var(--ok)} #dot.bad{background:var(--bad)}
 .badge{font:12px/1 ui-monospace,monospace;color:var(--dim);padding:4px 9px;border:1px solid var(--line);
  border-radius:20px;background:var(--card)}
 main{display:flex;flex-direction:column;gap:22px;padding:18px;max-width:1280px;margin:0 auto}
 /* 分组：每组一个小标题 + 内部栅格，避免十几张等高卡片乱序铺满 */
 .group{display:flex;flex-direction:column;gap:12px}
 .grouphd{margin:0;font-size:12px;letter-spacing:.14em;color:var(--dim);text-transform:uppercase;
  display:flex;align-items:center;gap:10px}
 .grouphd::after{content:"";flex:1;height:1px;background:var(--line)}
 /* ---- 可折叠分组 ----
    痛点：「滚动太长，找不到东西」—— 整页 4700px，一屏 600px 要滚 8 屏。
    折叠后默认只展开「驾驶控制 + 视野」（遥控/建图最常用），
    其余收起，整页压到约 1.5 屏，找东西不用滚。
    展开状态存 localStorage，下次打开保持。 */
 .group.collapsible > .grouphd{cursor:pointer;user-select:none;padding:4px 0;
  transition:color .15s}
 .group.collapsible > .grouphd:hover{color:var(--fg)}
 .group.collapsible > .grouphd::before{content:"▾";font-size:10px;color:var(--dim);
  transition:transform .18s;display:inline-block;width:12px}
 .group.collapsed > .grouphd::before{transform:rotate(-90deg)}
 .group.collapsed > .grouphd::after{background:linear-gradient(90deg,var(--line),transparent)}
 .group.collapsed > *:not(.grouphd){display:none!important}
 /* 折叠时在标题后面提示里面有几项 / 有没有故障，否则收起来就看不见问题 */
 .gsum{margin-left:auto;font:10px/1 ui-monospace,monospace;color:var(--dim);
  border:1px solid var(--line);border-radius:10px;padding:2px 7px;letter-spacing:0}
 .gsum.bad{color:var(--bad);border-color:rgba(248,81,73,.5);background:rgba(248,81,73,.1)}
 .gsum.warn{color:var(--warn);border-color:rgba(210,153,34,.5);background:rgba(210,153,34,.1)}
 .row{display:grid;gap:16px;grid-template-columns:1fr}
 @media(min-width:820px){.row.c2{grid-template-columns:1fr 1fr}.row.c3{grid-template-columns:1fr 1fr 1fr}}
 /* 视野（视频 | 地图）是遥控主界面，屏幕矮/窄时单独放宽：
    两块都是 4:3，并排才省滚动；600px 起就分两列。 */
 @media(min-width:600px){.row.vision{grid-template-columns:minmax(0,1fr) minmax(0,1fr)}}
 /* 网格项默认 min-width:auto，内容（视频 URL 输入框等）会把轨道撑歪，
    必须显式 minmax(0,1fr) 才是严格等宽。 */
 .row.vision>*{min-width:0}
 .split{display:grid;gap:16px;grid-template-columns:1fr}
 @media(min-width:980px){.split{grid-template-columns:minmax(0,1.15fr) minmax(0,1fr)}}
 /* 说明性文字统一成 callout，区别于日志用的等宽 pre */
 .note{margin:6px 0 0;font-family:inherit;font-size:12px;line-height:1.55;color:var(--dim);
  white-space:pre-wrap;word-break:break-word;max-height:none;overflow:visible;
  background:#11151d;border:1px solid var(--line);border-radius:8px;padding:9px 11px}
 .small{font-size:11px;color:var(--dim);margin-top:4px}
 #err{min-height:18px}
 #err:not(:empty){color:#ffc9c2;background:#1d1215;border-color:#4a2229;border-radius:8px;padding:8px 10px}
 .card{background:linear-gradient(180deg,var(--card),var(--card2));border:1px solid var(--line);
  border-radius:14px;padding:16px;box-shadow:var(--shadow)}
 h2{margin:0 0 12px;font-size:12px;letter-spacing:.1em;color:var(--dim);text-transform:uppercase;
  display:flex;align-items:center;gap:7px}
 h2::before{content:"";width:3px;height:13px;border-radius:2px;background:var(--accent)}
 button{width:100%;padding:12px;margin:0 0 8px;border-radius:10px;border:1px solid #2d3446;
  background:#232a38;color:var(--fg);font-size:15px;cursor:pointer;transition:all .12s ease}
 button:hover{background:#2b3345;border-color:#3a4258}
 button:active{transform:translateY(1px)}
 button:last-child{margin-bottom:0}
 button.stop{background:#3d1519;border-color:#7d2027}
 button.go{background:#14321c;border-color:#2b6a3a}
 /* 任务模式：当前模式高亮，未选中偏暗 */
 .modes{display:grid;grid-template-columns:1fr 1fr;gap:8px}
 .modes button{margin:0}
 .modes button.active{background:#173a5c;border-color:var(--accent);color:#cfe2ff;
  box-shadow:inset 0 0 0 1px var(--accent),0 0 12px rgba(76,141,255,.3)}
 .modes button .sub{display:block;font-size:11px;color:var(--dim);margin-top:2px}
 .modes button.active .sub{color:#9fc0f0}
 .pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
 .pad button{margin:0;font-size:17px;display:flex;flex-direction:column;align-items:center;line-height:1.15}
 .pad button .ar{font-size:11px;color:var(--dim);margin-top:2px}
 .pad button.on .ar{color:#cdeccd}
 /* 按下的键：高亮 + 内嵌，鼠标/键盘触发时都能看见 */
 .pad button.on{background:#2f6b3d;border-color:#5ad17a;color:#fff;box-shadow:inset 0 2px 6px rgba(0,0,0,.5);transform:translateY(1px)}
 .pad button{transition:background .08s,transform .05s}
 kbd{font-family:ui-monospace,monospace;background:#11151d;padding:1px 5px;border-radius:4px;color:var(--dim)}
 pre{margin:6px 0 0;font-size:12px;color:var(--dim);white-space:pre-wrap;word-break:break-all;max-height:180px;overflow:auto}
 .kv{display:grid;grid-template-columns:auto 1fr;gap:5px 10px;font-size:14px}
 .kv b{color:var(--dim);font-weight:500}
 .kv span{font-variant-numeric:tabular-nums}
 .cam{width:100%;border-radius:10px;background:#000;display:block;aspect-ratio:4/3;object-fit:contain;border:1px solid var(--line)}
 .camwrap{position:relative}
 .camwrap canvas.ovl{position:absolute;inset:0;width:100%;height:100%;pointer-events:none}
 .usbar{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px;margin-top:8px}
 .uscell{border:1px solid var(--line);border-radius:8px;padding:6px 8px;background:#0d1117;font:12px/1.35 ui-monospace,monospace;color:var(--dim);text-align:center}
 .uscell b{display:block;font-size:19px;font-weight:600;color:var(--fg);font-variant-numeric:tabular-nums;margin-top:2px}
 .uscell.warn{background:#3a1d05;border-color:#b45309;color:#fcd34d}
 .uscell.warn b{color:#fbbf24}
 .uscell.danger{background:#3b0d0d;border-color:#b91c1c;color:#fca5a5}
 .uscell.danger b{color:#f87171}
 #blindbar{margin-top:8px;padding:8px 10px;border-radius:8px;background:#0d1117;border:1px solid var(--line);font:12px/1.5 ui-monospace,monospace;color:var(--dim)}
 #blindbar.warn{background:#3a1d05;border-color:#b45309;color:#fde68a}
 #blindbar.danger{background:#3b0d0d;border-color:#b91c1c;color:#fecaca}
 #blindbar b{color:inherit}
 .camrow{display:flex;gap:8px;margin-top:8px}
 /* 地图卡顶部的后端下拉 + 三个开关：并排两列时这一行放不下，
    必须允许换行，否则整页横向溢出。 */
 .mapopt{display:flex;flex-wrap:wrap;gap:6px 8px;align-items:center;margin-bottom:8px}
 .mapopt select{flex:1 1 100%;min-width:0}
 .mapopt label{white-space:nowrap}
 /* flex:1 的 input 默认 min-width:auto（约 20 字符宽），两列布局下会把
    同一行的按钮顶出容器，必须压到 0 才能真正收缩。 */
 .camrow input{flex:1;min-width:0;padding:8px;border-radius:8px;border:1px solid #2d3446;background:#11151d;color:var(--fg);font:12px/1 ui-monospace,monospace}
 .camrow button{width:auto;margin:0;padding:8px 12px;font-size:13px}
 /* ---- 初始位姿取点/微调 ---- */
 .ipbox{margin-top:8px;padding:8px;border:1px solid #2d3446;border-radius:10px;background:#0f131a}
 .iprow{display:flex;align-items:center;gap:6px;margin-bottom:6px}
 .iprow:last-child{margin-bottom:0}
 .iplbl{font-size:12px;color:var(--dim);white-space:nowrap;min-width:48px}
 .ipnum{flex:1;min-width:0;padding:6px 8px;border-radius:8px;border:1px solid #2d3446;
        background:#11151d;color:var(--fg);font:12px/1 ui-monospace,monospace}
 .ipbtn{width:auto;margin:0;padding:5px 8px;font-size:12px;border-radius:8px;
        border:1px solid #2d3446;background:#171c26;color:var(--fg);cursor:pointer}
 .ipbtn:hover{background:#1e2532;border-color:#3d4a63}
 .ipbtn:active{transform:translateY(1px)}
 .ipgo{flex:1;width:auto;margin:0;padding:7px 10px;font-size:13px;font-weight:600;
       border-radius:8px;border:1px solid #2563eb;background:#1d4ed8;color:#fff;cursor:pointer}
 .ipgo:hover{background:#2563eb}
 .ipsel{width:auto;padding:5px 6px;border-radius:8px;border:1px solid #2d3446;
        background:#11151d;color:var(--fg);font-size:12px}
 .ipad{display:grid;grid-template-columns:repeat(3,26px);grid-template-rows:repeat(3,26px);
       gap:3px}
 .ipad .ipbtn{padding:0;width:26px;height:26px;line-height:1;font-size:13px}
 .ipad .ipgap{grid-column:2;grid-row:2}

 .goalrow{display:grid;grid-template-columns:1fr 1fr 1fr;gap:6px;margin:2px 0 8px}
 .goalrow input{width:100%;padding:8px;border-radius:8px;border:1px solid #2d3446;background:#11151d;color:var(--fg);font:12px/1 ui-monospace,monospace}
 .hint{display:flex;gap:6px;justify-content:center;margin-top:10px;font-size:11px;color:var(--dim)}
 .hint kbd{min-width:22px;text-align:center}
 #tvin{display:flex;gap:10px;justify-content:space-between;margin-top:10px;font:12px/1.4 ui-monospace,monospace;color:var(--dim)}
 #tvin b{color:var(--ok);font-weight:500}
 .spd{display:flex;flex-direction:column;gap:10px;margin:12px 0 4px}
 .spd label{display:flex;align-items:center;gap:8px;font-size:13px;color:var(--dim)}
 .spd label output{color:var(--fg);font-variant-numeric:tabular-nums;min-width:38px}
 .spd input[type=range]{flex:1;accent-color:var(--accent);height:4px}
 .modulegrid{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:10px}
 .modulegrid label{display:flex;align-items:center;gap:8px;padding:8px;border:1px solid var(--line);border-radius:6px}
 .modulegrid input{accent-color:var(--accent)}
 .modulegrid select{grid-column:1/-1;padding:8px;border:1px solid #2d3446;border-radius:6px;background:#11151d;color:var(--fg)}
 /* 模式刚需参考表：告诉用户每个模式最少要开哪些模块，方便对照上面的勾选 */
 .modereq{width:100%;border-collapse:collapse;margin-top:10px;font-size:12px}
 .modereq th,.modereq td{text-align:left;padding:5px 6px;border-bottom:1px solid var(--line);vertical-align:top}
 .modereq th{color:var(--dim);font-weight:500;font-size:11px;letter-spacing:.05em}
 .modereq td b{color:var(--fg);font-weight:500}
 .modereq .need{color:var(--accent);font-weight:600;white-space:nowrap}
 .modereq .none{color:var(--dim)}
 .modereq tr:last-child td{border-bottom:0}
 .modereq .opt{color:var(--dim);font-weight:400}
 /* 语音横幅：命中指令时从顶部滑入，几秒后自动淡出。sticky 贴在 header 下方 */
 #voicebar{position:sticky;top:53px;z-index:4;display:none;align-items:center;gap:10px;
  margin:0 auto;max-width:1280px;padding:10px 18px;
  background:linear-gradient(90deg,#173a5c,#14321c);border:1px solid var(--accent);
  border-radius:12px;box-shadow:0 6px 20px rgba(0,0,0,.45);
  opacity:0;transform:translateY(-8px);transition:opacity .25s,transform .25s}
 #voicebar.show{display:flex;opacity:1;transform:none}
 #voicebar .mic{font-size:18px}
 #voicebar .said{font-size:16px;font-weight:600;color:#fff;flex:1;
  white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
 #voicebar .arrow{color:var(--dim)}
 #voicebar .act{font-size:14px;padding:4px 12px;border-radius:20px;
  background:#0d1117;border:1px solid var(--accent);color:#cfe2ff;white-space:nowrap}
 /* 语音助手卡片：状态灯 + 唤醒倒计时 + 识别记录列表 */
 .vstate{display:flex;align-items:center;gap:10px;padding:10px 12px;border-radius:10px;
  background:#11151d;border:1px solid var(--line);margin-bottom:10px}
 .vstate .lamp{width:12px;height:12px;border-radius:50%;background:var(--dim);flex:none;
  box-shadow:0 0 8px currentColor}
 .vstate.idle .lamp{background:var(--dim)}
 .vstate.awake{border-color:var(--warn);background:#1d1708}
 .vstate.awake .lamp{background:var(--warn);animation:pulse 1s infinite}
 .vstate.cmd{border-color:var(--ok);background:#0f1a12}
 .vstate.cmd .lamp{background:var(--ok)}
 @keyframes pulse{0%,100%{opacity:1}50%{opacity:.35}}
 .vstate .txt{font-size:14px;font-weight:600}
 .vstate .cd{margin-left:auto;font:13px/1 ui-monospace,monospace;color:var(--warn)}
 /* 麦克风电平条：现场"叫不醒"先看这里有没有反应 */
 .micbar{margin-top:8px;font:11px/1.4 ui-monospace,monospace;color:var(--dim)}
 .micbar .track{position:relative;height:8px;border-radius:4px;background:#11151d;
   border:1px solid var(--line);overflow:hidden;margin-top:3px}
 .micbar .fill{position:absolute;left:0;top:0;bottom:0;width:0%;background:#22c55e;transition:width .12s linear}
 .micbar .fill.mid{background:#eab308}
 .micbar .fill.hot{background:#ef4444}
 .micbar .peak{position:absolute;top:0;bottom:0;width:2px;background:#e5e7eb;opacity:.85}
 .micbar .row{display:flex;justify-content:space-between;gap:8px}
 .micbar b{color:var(--fg);font-weight:600}
 .vlog{display:flex;flex-direction:column;gap:4px;max-height:220px;overflow:auto}
 .vlog .row{display:flex;align-items:baseline;gap:8px;font-size:13px;padding:4px 2px;
  border-bottom:1px solid var(--line)}
 .vlog .row:last-child{border-bottom:0}
 .vlog .t{font:11px/1 ui-monospace,monospace;color:var(--dim);flex:none}
 .vlog .said{flex:1;color:var(--fg);word-break:break-all}
 .vlog .row.cmd .said{color:#cfe2ff}
 .vlog .badge{font-size:11px;padding:2px 8px;border-radius:12px;flex:none;
  background:#173a5c;color:#cfe2ff;border:1px solid var(--accent)}
 .vlog .empty{color:var(--dim);font-size:12px;padding:8px 0;text-align:center}
 /* 云端回复气泡：右对齐绿框；离线兜底灰框带角标 */
 .vlog .row.reply{justify-content:flex-end}
 .vlog .bubble{max-width:82%;font-size:13px;line-height:1.45;padding:6px 10px;
  border-radius:12px 12px 3px 12px;background:#12291a;border:1px solid #2b6a3a;color:#d8f3dc}
 .vlog .row.reply.offline .bubble{background:#1a1d24;border-color:var(--line);color:var(--dim);
  border-radius:12px 12px 3px 12px}
 .vlog .bubble .src{display:block;font-size:10px;color:var(--dim);margin-top:2px}
 /* 人工播报输入区：多行 textarea + 右下角字数/按钮。
  此前是单行 input，在 3 列布局的语音卡片里宽度只有百余 px，
   长句完全看不全；textarea 换行显示、可手动拖高。 */
 .sayrow{display:flex;flex-direction:column;gap:6px;margin-top:10px}
 .sayrow textarea{width:100%;box-sizing:border-box;min-height:68px;resize:vertical;
  padding:9px 10px;font:13px/1.5 inherit;background:#0d1117;color:var(--fg);
  border:1px solid var(--line);border-radius:8px}
 .sayrow textarea:focus{outline:none;border-color:var(--accent)}
 .sayrow textarea::placeholder{color:var(--dim)}
 .sayact{display:flex;align-items:center;gap:8px;justify-content:flex-end}
 .sayact .cnt{font:11px/1 ui-monospace,monospace;color:var(--dim);margin-right:auto}
 .sayact button{margin:0;white-space:nowrap;min-width:72px}
 .sayact button:disabled{opacity:.5;cursor:not-allowed}
 .vlog .row.say .said{color:#ffe8a3}
/* ---------- 点位（POI）列表 ---------- */
.poihd{display:flex;align-items:center;gap:6px;margin:10px 0 6px}
.poiht{font-size:12px;color:var(--dim);letter-spacing:.5px;flex:1}
.poihd button{width:auto;margin:0;padding:4px 10px;font-size:12px;border-radius:8px}
.poihd .poiadd{color:#9ec1ff;border-color:#2f4670;background:#182236}
.poihd .poiadd:hover{background:#1e2b44;border-color:#3d5a8c}
.poirow{display:flex;align-items:center;gap:8px;padding:6px 8px;border-radius:8px;
  border:1px solid transparent;transition:background .12s,border-color .12s}
.poirow:hover{background:#1a2130}
.poirow.sel{background:#1d2637;border-color:#3d5a8c}
.poinm{flex:1;min-width:0;cursor:pointer;font-size:12.5px;display:flex;align-items:center;gap:6px;
  overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
.poidot{width:8px;height:8px;border-radius:50%;background:#8fa4c8;flex:none;
  box-shadow:0 0 0 2px rgba(143,164,200,.18)}
.poidot.sel{background:#ffc83c;box-shadow:0 0 0 2px rgba(255,200,60,.25)}
.poicd{color:#5f6b80;font-size:11px;font-family:ui-monospace,monospace;margin-left:2px}
.poiact{display:flex;gap:4px;flex:none;opacity:.35;transition:opacity .12s}
.poirow:hover .poiact,.poirow.sel .poiact{opacity:1}
.poiact button{width:auto;margin:0;padding:3px 8px;font-size:11.5px;border-radius:7px;
  background:#1c2331;border:1px solid #2d3446;color:var(--fg)}
.poiact button:hover{background:#243044;border-color:#3d5a8c}
.poiact button.del:hover{background:#3a1f1f;border-color:#7a3030;color:#ff8b80}

/* ---------- 通用弹窗 ---------- */
.dlgmask{display:none;position:fixed;inset:0;background:rgba(4,6,10,.62);
  z-index:200;align-items:center;justify-content:center;backdrop-filter:blur(2px)}
.dlgbox{background:var(--card);border:1px solid var(--line);border-radius:14px;
  box-shadow:0 12px 40px rgba(0,0,0,.55);width:min(360px,92vw);padding:0;overflow:hidden}
.dlghd{display:flex;align-items:center;padding:14px 16px 10px;font-size:14px;font-weight:600}
.dlghd span:first-child{flex:1}
.dlgx{cursor:pointer;color:var(--dim);font-size:20px;line-height:1;padding:0 4px}
.dlgx:hover{color:var(--fg)}
.dlgrow{display:flex;align-items:center;gap:10px;padding:6px 16px}
.dlgrow label{width:64px;flex:none;font-size:12px;color:var(--dim)}
.dlgrow input{flex:1;min-width:0;padding:8px 10px;border-radius:8px;
  border:1px solid #2d3446;background:#11161f;color:var(--fg);font-size:13px}
.dlgrow input:focus{outline:none;border-color:#3d5a8c;background:#141b26}
.dlgcoord{font-family:ui-monospace,monospace;font-size:12px;color:#9aa7bd}
.dlgf{display:flex;gap:8px;padding:14px 16px 16px;justify-content:flex-end}
.dlgf button{width:auto;margin:0;padding:8px 18px;font-size:13px;border-radius:9px}
.dlgf .ghost{background:#1a2130;border:1px solid #2d3446;color:var(--fg)}
.dlgf .ghost:hover{background:#222b3c}
.dlgf .go{background:#2b5fd9;border:1px solid #3d6fe0;color:#fff}
.dlgf .go:hover{background:#366ae0}

.poiempty{color:var(--dim);font-size:12px;padding:8px 2px;line-height:1.6}
.poial{color:#5f6b80;font-size:11px;margin-left:4px}

/* ---- 顶栏状态条 ----
   原来「状态」卡片里的关键数字（模式/MQTT/电压/速度/雷达）要滚到第 3 屏
   才看得到，而它们正是遥控时最需要随时瞄一眼的东西。
   提一条精简版到 header 下方常驻，任何时候都在视野里。 */
#topstrip{display:flex;align-items:center;gap:16px;padding:7px 20px;flex-wrap:wrap;
  border-bottom:1px solid var(--line);background:rgba(13,16,23,.72);
  backdrop-filter:blur(6px);font:11px/1 ui-monospace,monospace;color:var(--dim);
  position:sticky;top:0;z-index:40}
#topstrip .ts{display:flex;align-items:center;gap:5px;white-space:nowrap}
#topstrip .ts b{font-weight:600;color:var(--fg)}
#topstrip .ts .lbl{color:#5f6b80}
#topstrip .ts.ok b{color:var(--ok)}
#topstrip .ts.warn b{color:var(--warn)}
#topstrip .ts.bad b{color:var(--bad)}
#topstrip .sep{width:1px;height:12px;background:var(--line)}
#topstrip .sp{flex:1}

/* ---- 健康看板 ---- */
.health{display:grid;grid-template-columns:repeat(auto-fill,minmax(148px,1fr));gap:8px}
.hitem{display:flex;flex-direction:column;gap:3px;padding:8px 10px;border-radius:8px;
  background:var(--card2);border:1px solid var(--line);position:relative;overflow:hidden}
.hitem::before{content:'';position:absolute;left:0;top:0;bottom:0;width:3px;background:var(--dim)}
.hitem.ok::before{background:var(--ok)}
.hitem.stale::before{background:var(--warn)}
.hitem.down::before{background:var(--bad)}
.hitem.idle::before{background:#3d4657}
.hhd{display:flex;align-items:center;gap:6px;font-size:12px;color:var(--fg)}
.hdot{width:7px;height:7px;border-radius:50%;background:var(--dim);flex:none}
.hitem.ok .hdot{background:var(--ok);box-shadow:0 0 6px var(--ok)}
.hitem.stale .hdot{background:var(--warn);box-shadow:0 0 6px var(--warn)}
.hitem.down .hdot{background:var(--bad);box-shadow:0 0 6px var(--bad)}
.hdet{font-size:10.5px;line-height:1.4;color:var(--dim);word-break:break-word}
.hitem.down .hdet{color:#e0847c}
.hitem.stale .hdet{color:#d7b26a}
.hsum{display:flex;align-items:center;gap:10px;margin-bottom:10px;font-size:12px}
.hbadge{padding:3px 9px;border-radius:20px;font:11px/1 ui-monospace,monospace;
  border:1px solid var(--line);color:var(--dim)}
.hbadge.ok{color:var(--ok);border-color:rgba(63,185,80,.45);background:rgba(63,185,80,.10)}
.hbadge.stale{color:var(--warn);border-color:rgba(210,153,34,.45);background:rgba(210,153,34,.10)}
.hbadge.down{color:var(--bad);border-color:rgba(248,81,73,.45);background:rgba(248,81,73,.10)}
.hbtn{margin-top:6px;padding:5px 10px;font-size:11px;border-radius:6px;cursor:pointer;
  background:#242c3c;border:1px solid var(--line);color:var(--fg);transition:.15s}
.hbtn:hover:not(:disabled){background:#2d3749;border-color:#39445a}
.hbtn.go{background:#1f4a2a;border-color:#2f6b3d;color:#7ee093}
.hbtn.go:hover:not(:disabled){background:#265c33}
.hbtn:disabled{opacity:.55;cursor:default}

/* ---------- Control-room visual system ---------- */
:root{--bg:#081219;--card:#10202a;--card2:#142731;--fg:#eef6f6;
  --dim:#9bb0b9;--line:#29404a;--ok:#58d6aa;--bad:#ff716d;
  --warn:#f3bf5e;--accent:#55d4c6;--shadow:0 14px 36px rgba(0,0,0,.22)}
body{background:
  radial-gradient(900px 520px at 80% -20%,rgba(34,91,99,.28),transparent 72%),
  linear-gradient(180deg,#0b1820 0%,var(--bg) 42rem)}
header{min-height:62px;padding:12px clamp(18px,3vw,42px);
  background:rgba(8,18,25,.94);border-color:rgba(132,177,188,.18);
  box-shadow:0 8px 26px rgba(0,0,0,.2)}
header b{font-size:19px;letter-spacing:.045em}
#dot{box-shadow:0 0 0 4px rgba(255,113,109,.13),0 0 15px currentColor}
#dot.ok{box-shadow:0 0 0 4px rgba(88,214,170,.13),0 0 15px currentColor}
.badge{padding:7px 11px;background:#142731;border-color:#29404a}
#topstrip{top:62px;gap:8px;padding:9px clamp(18px,3vw,42px);
  background:rgba(13,29,38,.96);border-color:rgba(132,177,188,.16)}
#topstrip .ts{gap:7px;padding:6px 10px;border:1px solid rgba(132,177,188,.15);
  border-radius:9px;background:rgba(22,43,53,.72)}
#topstrip .ts .lbl{color:#91aab3}
#topstrip .ts b{font-size:11px}
#topstrip .sep{display:none}
#topstrip .sp{min-width:8px}
main{max-width:1680px;gap:28px;padding:clamp(20px,2.6vw,40px)}
.group{gap:13px}
.grouphd{font-size:12px;letter-spacing:.1em;color:#c0d0d4}
.group.collapsible>.grouphd{padding:7px 4px}
.group.collapsible>.grouphd::before{color:var(--accent)}
.row{gap:14px}
.row.c3{grid-template-columns:minmax(0,1fr)}
.row.vision{grid-template-columns:minmax(0,1fr)}
.split{gap:16px}
.card{padding:clamp(16px,1.4vw,22px);border-radius:17px;
  background:linear-gradient(155deg,#142832 0%,#10212a 70%);
  border-color:rgba(132,177,188,.19);box-shadow:0 12px 28px rgba(0,0,0,.17);
  transition:border-color .18s,box-shadow .18s}
.card:focus-within{border-color:rgba(85,212,198,.58);
  box-shadow:0 14px 32px rgba(0,0,0,.22)}
.card>h2{font-size:11px;letter-spacing:.12em;color:#bdd0d4;margin-bottom:15px}
.card>h2::before{height:16px;width:3px;background:var(--accent)}
button{min-height:43px;border-color:#35505b;
  background:linear-gradient(180deg,#263d47,#1b303a);box-shadow:none}
button:hover{background:#2b4651;border-color:#52717c}
button:focus-visible,a:focus-visible,input:focus-visible,select:focus-visible,
textarea:focus-visible{outline:2px solid var(--accent);outline-offset:2px}
button.stop{background:linear-gradient(180deg,#6a292c,#451e22);
  border-color:#a94e50;color:#ffe9e8}
button.stop:hover{background:#783236}
button.go{background:linear-gradient(180deg,#24634c,#194936);
  border-color:#419777;color:#e4fff5}
button.go:hover{background:#2a7357}
.modes{gap:7px}
.modes button{min-height:48px;background:#182d37;border-color:#304852}
.modes button.active{background:linear-gradient(145deg,#15554f,#173e47);
  border-color:var(--accent);color:#e4fffa;box-shadow:inset 0 0 0 1px rgba(85,212,198,.3)}
.modes button .sub{color:#9bb0b9}
.modes button.active .sub{color:#bcefe7}
.pad{gap:7px}
.pad button{min-height:52px;border-radius:12px;background:#1a303a}
.pad button.on{background:#17675d;border-color:#67e1c8;color:#f0fffc;
  box-shadow:inset 0 0 0 1px rgba(103,225,200,.25)}
.hint{color:#9bb0b9}
kbd{background:#0b1820;border:1px solid #29404a;color:#c0d0d4}
.spd{margin-top:15px}
.spd label{color:#b5c7cc;white-space:nowrap;font-size:12px;gap:5px}
.spd label input[type=range]{min-width:60px;flex:1 1 72px}
.spd input[type=range]{accent-color:var(--accent)}
#tvin{padding-top:10px;border-top:1px solid rgba(132,177,188,.15)}
#tvin b{color:#74e6bd}
.group[data-g=drive] .card:last-child{border-color:rgba(255,113,109,.28)}
.group[data-g=drive] .card:last-child>h2::before{background:var(--bad)}
.group[data-g=drive] .card:last-child button.stop{font-weight:700}
.cam{aspect-ratio:16/9;border-color:#38535e;background:#050a0e}
.camwrap{overflow:hidden;border-radius:12px;background:#050a0e}
#camstate{display:flex;align-items:center;gap:7px}
#camstate::before{content:"";width:7px;height:7px;border-radius:50%;
  background:var(--warn);box-shadow:0 0 8px currentColor}
.uscell,#blindbar,.ipbox,.note{border-color:rgba(132,177,188,.18);
  background:rgba(8,20,27,.64)}
.uscell{padding:9px 8px;color:#a9bec4}
.uscell b{font-size:20px}
#blindbar{border-radius:10px}
.camrow input,.ipnum,.goalrow input,.modulegrid select,.mapopt select,
.dlgrow input,.sayrow textarea{border-color:#35505b;background:#0c1b23;color:var(--fg)}
.camrow input:focus,.ipnum:focus,.goalrow input:focus,.modulegrid select:focus,
.mapopt select:focus,.dlgrow input:focus,.sayrow textarea:focus{outline:none;
  border-color:var(--accent);box-shadow:0 0 0 3px rgba(85,212,198,.13)}
.goalrow{gap:7px}
.modulegrid label{border-color:rgba(132,177,188,.2);background:rgba(8,20,27,.42)}
/* ---- 安全卡：原本 529px 宽 × 87px 高只放两个按钮，大片空白。
   改成「左按钮 + 右状态」横排，横向空间用满，高度不变。 ---- */
.safecard{border-color:rgba(255,113,109,.26)}
.safecard>h2::before{background:var(--bad)}
.safecard>h2{margin-bottom:11px}
/* 空 #err 是一个有 padding 的 pre，会白占 ~57px；旧规则里靠
   @media(min-width:701px) 的 #err:empty{display:none} 兜着，
   那条规则删掉后必须在这里补回来。 */
.safecard>#err:empty{display:none}
.safe-inline{display:flex;align-items:center;gap:10px;flex-wrap:wrap}
/* 关键：全局 button 是 width:100%，flex:0 0 auto 的 basis 也就成了整行宽，
   不显式写 width:auto 的话两个按钮各占一行，.safe-inline 会被撑到 143px。 */
.safe-inline>button{flex:0 0 auto;width:auto;min-width:104px;margin:0}
.safe-inline>button.stop{font-weight:700}
.safe-keys{display:flex;gap:6px;flex-wrap:wrap;margin-left:auto}
.sk{display:inline-flex;align-items:center;gap:5px;padding:5px 9px;
  border:1px solid rgba(132,177,188,.18);border-radius:8px;
  background:rgba(8,20,27,.5);font-size:11px;color:#93aab2;white-space:nowrap}
.sk b{font-size:11px;color:#cfdde0;font-weight:600}
.sk.ok{border-color:rgba(88,214,170,.34)}
.sk.ok b{color:#86edc7}
.sk.bad{border-color:rgba(255,113,109,.4)}
.sk.bad b{color:#ffaaa6}
.sk.warn{border-color:rgba(243,191,94,.36)}
.sk.warn b{color:#ffdc91}
/* ---- 位姿速览：贴在视频卡下方，现场遥控最常看的数据 ---- */
.posebar{display:grid;grid-template-columns:repeat(auto-fit,minmax(96px,1fr));
  gap:7px;margin-top:9px}
.pcell{padding:7px 10px;border:1px solid rgba(132,177,188,.17);
  border-radius:9px;background:rgba(8,20,27,.5);min-width:0}
.plbl{display:block;font-size:10px;letter-spacing:.04em;color:#8199a1;
  margin-bottom:2px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.pcell b{display:block;font:600 13px/1.25 ui-monospace,monospace;
  color:#dff0f0;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.pcell b.dimv{color:#8496a0;font-weight:400}
.health{gap:10px}
.hitem{padding:11px 13px;border-radius:12px;background:#172d37;
  border-color:rgba(132,177,188,.14)}
.hbadge.ok{color:#86edc7;border-color:rgba(88,214,170,.42);background:rgba(88,214,170,.1)}
.hbadge.stale{color:#ffdc91;border-color:rgba(243,191,94,.42);background:rgba(243,191,94,.1)}
.hbadge.down{color:#ffaaa6;border-color:rgba(255,113,109,.42);background:rgba(255,113,109,.1)}
.poirow:hover{background:#19343e}
.poirow.sel{background:#17424a;border-color:#3e8588}
.vstate{background:#0d1d25;border-color:#29404a}
.vstate.awake{background:#2d2816}
.vstate.cmd{background:#10291f}
.micbar .track{background:#0b1820;border-color:#29404a}
.sayrow textarea{min-height:76px}
.modereq th,.modereq td{padding:8px 7px}
#voicebar{top:106px}
@media(min-width:900px){
  .row.c3{grid-template-columns:repeat(2,minmax(0,1fr))}
  .row.c3>.card:last-child{grid-column:1/-1;display:grid;
    grid-template-columns:1fr 1fr;gap:8px;align-content:center}
  .row.c3>.card:last-child>h2,.row.c3>.card:last-child>#err{grid-column:1/-1}
  .row.c3>.card:last-child>button{margin:0}
  /* 安全卡（.safecard）现在只有一个 .safe-inline 子块，两列网格会把
     它压到一半宽（338px）导致状态胶囊换行。改成单列，整行可用。 */
  .row.c3>.card.safecard:last-child{grid-template-columns:minmax(0,1fr)}
  .row.vision{grid-template-columns:minmax(0,1fr)}
}
@media(min-width:1180px){
  .group[data-g=drive] .row.c3{grid-template-columns:repeat(2,minmax(0,1fr))}
  /* 安全卡原来被拆成 1fr 1fr 两列，只有两个按钮 → 529px 宽里空掉一大半。
     现在整行交给 .safe-inline（flex：按钮定宽 + 状态胶囊吃掉余量）。 */
  .group[data-g=drive] .row.c3>.card:last-child{grid-column:1/-1;
    grid-template-columns:minmax(0,1fr)}
  .group[data-g=drive] .row.c3>.card:last-child>.safe-inline{
    grid-column:1/-1}
  .group[data-g=drive] .row.c3>.card:last-child>#err{grid-column:1/-1}
  .group[data-g=drive] .row.c3>.card:last-child>button{margin:0}
  .group[data-g=drive] .modes{grid-template-columns:repeat(3,minmax(0,1fr))}
  .group[data-g=drive] .modes button{min-height:44px;padding:8px 4px;font-size:13px}
  .group[data-g=drive] .modes button .sub{font-size:10px}
  .group[data-g=drive] .row.c3>.card:nth-child(2) .pad button{min-height:44px;padding:7px 4px}
  .group[data-g=drive] .goalrow{grid-template-columns:repeat(2,minmax(0,1fr))}
  .group[data-g=drive] .goalrow #gyaw{grid-column:1/-1}
  .group[data-g=view] .row.vision{grid-template-columns:minmax(0,1fr)}
  .group[data-g=view] .row.vision>.card:first-child{
    display:grid;grid-template-columns:minmax(0,1.55fr) minmax(210px,1fr);
    gap:9px;align-items:start}
  .group[data-g=view] .row.vision>.card:first-child>h2{grid-column:1/-1;margin-bottom:2px}
  .group[data-g=view] .row.vision>.card:first-child>.camwrap{
    grid-column:1;grid-row:2/8;align-self:stretch;min-height:0}
  /* camwrap 里画布是 16:9：宽度 354px 只有 199px 高，但右侧一栏
     (#camstate→camhelp 共 6 行) 要 313px，卡片高度就会少 126px
     并把内容顶出去。给 camwrap 一个和侧栏匹配的 min-height，
     画布用 object-fit:contain 吃掉多余高度。 */
  .group[data-g=view] .row.vision>.card:first-child>.camwrap>.cam{
    height:100%}
  .group[data-g=view] .row.vision>.card:first-child>#camstate{
    grid-column:2;grid-row:2;margin:0}
  .group[data-g=view] .row.vision>.card:first-child>#blindbar{
    grid-column:2;grid-row:3;margin:0}
  .group[data-g=view] .row.vision>.card:first-child>.usbar{
    grid-column:2;grid-row:4;margin:0;gap:5px}
  .group[data-g=view] .row.vision>.card:first-child>.camquality{
    grid-column:2;grid-row:5;gap:4px!important;margin:0!important}
  .group[data-g=view] .row.vision>.card:first-child>.camquality button{
    min-width:0;padding:7px 3px;font-size:11px;line-height:1.2}
  .group[data-g=view] .row.vision>.card:first-child>.camrow{
    grid-column:2;grid-row:6;margin:0}
  .group[data-g=view] .row.vision>.card:first-child>.camhelp{
    grid-column:2;grid-row:7;padding:8px 10px;border:1px solid rgba(132,177,188,.18);
    border-radius:9px;background:rgba(8,20,27,.64)}
  /* 位姿速览占满卡片底部整行：4 个格子正好均分 748px，
     不会像塞在 250px 侧栏里那样挤成两行。 */
  .group[data-g=view] .row.vision>.card:first-child>.posebar{
    grid-column:1/-1;grid-row:8;margin-top:2px}
  .camhelp summary{font-size:11px;color:var(--dim);cursor:pointer}
  .camhelp .note{margin:8px 0 0;padding:0;border:0;background:transparent}
  .uscell{padding:6px 4px}
  .uscell b{font-size:16px;margin-top:2px}
}
@media(min-width:1180px) and (max-width:1279px){
  .spd label{font-size:11px;gap:3px}
  .spd label input[type=range]{min-width:48px;flex-basis:54px}
}
@media(min-width:1180px){
  main{display:grid;grid-template-columns:repeat(12,minmax(0,1fr));
    align-items:stretch;gap:18px;
    /* 内容比视口矮时（1366×900 下只到 762px），页面尾部会空出 100+px。
       让 main 至少占满首屏，两列跟着拉伸，空白就被卡片吃掉。 */
    min-height:calc(100vh - 142px)}
  .workspace-column{display:flex;flex-direction:column;gap:18px;min-width:0}
  /* 左列：驾驶控制组吃掉余量，其中「任务模式/人工控制」两张卡等高拉伸。 */
  .control-stack>.group[data-g=drive]{flex:1 1 auto;display:flex;
    flex-direction:column}
  /* 右列：视野组吃掉余量，多余高度全部顺延给视频，画面变大而不是留黑边。 */
  .view-stack>.group[data-g=view]{flex:1 1 auto;display:flex;
    flex-direction:column}
  .control-stack>.group[data-g=drive]>.row.c3,
  .view-stack>.group[data-g=view]>.row.vision{flex:1 1 auto}
  .view-stack>.group[data-g=view]>.row.vision>.card:first-child{height:100%}
  .view-stack>.group[data-g=view]>.row.vision>.card:first-child>.camwrap{
    align-self:stretch}
  .control-stack{grid-column:1/7}
  .view-stack{grid-column:7/-1}
  .group.collapsible[data-g=tele].collapsed,
  .group.collapsible[data-g=load].collapsed,
  .group.collapsible[data-g=sys].collapsed{
    gap:0;padding:10px 14px;border:1px solid rgba(132,177,188,.18);
    border-radius:14px;background:linear-gradient(145deg,#142832,#10212a)}
  .group.collapsible[data-g=tele].collapsed>.grouphd,
  .group.collapsible[data-g=load].collapsed>.grouphd,
  .group.collapsible[data-g=sys].collapsed>.grouphd{
    padding:3px 2px;font-size:12px;letter-spacing:.04em}
  .group.collapsible[data-g=tele].collapsed>.grouphd::after,
  .group.collapsible[data-g=load].collapsed>.grouphd::after,
  .group.collapsible[data-g=sys].collapsed>.grouphd::after{display:none}
}
@media(min-width:1280px){
  /* 原来这里把分列覆写成 5/7（left 1/6、right 6/-1）：左列只剩 529px 却要
     放 3 张卡（3 个输入框 + 5 个模式按钮），右列 748px 只放一个视频，
     宽度明显失衡。删掉覆写即回到上面的 6/6 均分。 */
}
@media(max-width:1179px){
  .workspace-column{display:contents}
  .group[data-g=drive]{order:1}
  .group[data-g=view]{order:2}
  .group[data-g=tele]{order:3}
  .group[data-g=load]{order:4}
  .group[data-g=sys]{order:5}
}
@media(max-width:700px){
  header{min-height:54px;padding:9px 14px}
  #topstrip{top:54px;gap:6px;flex-wrap:nowrap;overflow-x:auto;
    scrollbar-width:none;padding:7px 12px}
  #topstrip::-webkit-scrollbar{display:none}
  #topstrip .sp{min-width:0}
  #topstrip .ts{padding:6px 8px}
  main{padding:18px 12px 30px;gap:24px}
  .row.c2,.split,.row.vision,.row.c3{grid-template-columns:minmax(0,1fr)}
  .row.c3>.card:last-child{grid-column:auto;display:block}
  .row.c3>.card:last-child>button{margin:0 0 8px}
  #voicebar{top:98px;width:calc(100% - 24px);padding:10px 12px}
}
header #mode{display:none}
/* 这里原本有一条 @media(min-width:701px) 规则，把安全卡强制成
   「标题 .32fr + 按钮 1fr + 按钮 1fr」三列 —— 这正是旧版安全卡
   529px 宽却只放两个按钮、右边一大片空白的来源。安全卡已改成
   .safe-inline（按钮 + 状态胶囊单行 flex），该规则全部删除。 */

/* ---------- Clear workbench ---------- */
:root{color-scheme:light;--bg:#f1f5f6;--card:#fff;--card2:#f7fafb;
  --fg:#1c3038;--dim:#60747c;--line:#d7e1e4;--ok:#13845f;
  --bad:#c33d3d;--warn:#9a6500;--accent:#087f82;--shadow:0 3px 12px rgba(24,52,62,.06)}
body{background:var(--bg);color:var(--fg)}
header{min-height:60px;padding:10px clamp(18px,3vw,40px);background:#fff;
  border-color:var(--line);box-shadow:0 1px 3px rgba(24,52,62,.04)}
header b{font-size:18px;color:#18323c;letter-spacing:0}
#dot{box-shadow:0 0 0 4px rgba(195,61,61,.1)}
#dot.ok{box-shadow:0 0 0 4px rgba(19,132,95,.1)}
.badge{background:#f5f8f9;border-color:var(--line);color:#4d626b}
#topstrip{top:60px;gap:8px;padding:9px clamp(18px,3vw,40px);
  background:#f7f9fa;border-color:var(--line);color:#526870}
#topstrip .ts{padding:7px 10px;border:1px solid #dce5e7;border-radius:8px;
  background:#fff}
#topstrip .ts .lbl{color:#71838a}
#topstrip .ts b{font-size:12px;color:#29434c}
#topstrip .ts.ok b{color:#13845f}
#topstrip .ts.warn b{color:#9a6500}
#topstrip .ts.bad b{color:#c33d3d}
main{max-width:1600px;min-height:0;gap:26px;
  padding:22px clamp(18px,2.4vw,36px) 40px}
.workspace-column{min-width:0}
.group{gap:12px}
.grouphd{font-size:15px;letter-spacing:0;color:#263f49}
.group.collapsible>.grouphd{padding:4px 2px}
.group.collapsible>.grouphd::before{font-size:12px;color:var(--accent)}
.group.collapsed>.grouphd::after{background:linear-gradient(90deg,#d7e1e4,transparent)}
.gsum{font-size:11px;color:#526870;border-color:#d7e1e4;background:#fff}
.gsum.bad{color:#b83232;border-color:#e4b7b7;background:#fff4f3}
.gsum.warn{color:#875900;border-color:#e8d4a9;background:#fff9e9}
.card{padding:18px;border:1px solid #dce5e7;border-radius:13px;
  background:#fff;box-shadow:0 2px 9px rgba(24,52,62,.045);transition:border-color .15s,box-shadow .15s}
.card:focus-within{border-color:#69b9b5;box-shadow:0 0 0 3px rgba(8,127,130,.08)}
h2{color:#304a53;letter-spacing:0;text-transform:none}
.card>h2{font-size:13px;letter-spacing:0;color:#38535c;margin-bottom:14px}
.card>h2::before{height:15px;width:3px;background:#128d8a}
button{min-height:42px;padding:9px 12px;border:1px solid #d1dfe2;border-radius:9px;
  background:#f5f8f9;color:#203a44;box-shadow:none;font-size:14px}
button:hover{background:#eaf2f3;border-color:#a9c5c9}
button:active{transform:translateY(1px)}
button.stop{background:#fff1f0;border-color:#e5b6b3;color:#a93232}
button.stop:hover{background:#ffe5e3;border-color:#d58e8a}
button.go{background:#e8f5f0;border-color:#acd6c5;color:#176b50}
button.go:hover{background:#dbefe7;border-color:#87c6ad}
button:focus-visible,a:focus-visible,input:focus-visible,select:focus-visible,
textarea:focus-visible{outline:2px solid #087f82;outline-offset:2px}
.modes{grid-template-columns:repeat(2,minmax(0,1fr));gap:8px}
.modes button{min-height:52px;background:#f7f9fa;border-color:#d9e3e5}
.modes button.active{background:#e5f4f2;border-color:#62aaa5;color:#145c5a;
  box-shadow:inset 0 0 0 1px rgba(8,127,130,.14)}
.modes button .sub{color:#6b7e85}
.modes button.active .sub{color:#347c78}
.pad{gap:7px}
.pad button{min-height:48px;background:#f3f7f8;border-color:#d5e0e2;color:#23404a}
.pad button.on{background:#dff3ef;border-color:#3da99a;color:#145c55;
  box-shadow:inset 0 0 0 1px rgba(8,127,130,.16)}
.pad button .ar{color:#71858c}
.hint{color:#687d84}
kbd{background:#f2f6f7;border:1px solid #d7e1e4;color:#526870}
.spd label{color:#526870}
.spd label output{color:#203a44}
#tvin{border-color:#e1e8e9;color:#526870}
#tvin b{color:#13845f}
.safecard{border-color:#ead3d1;background:#fffdfd}
.safecard>h2::before{background:#c33d3d}
.safe-inline{gap:8px}
.safe-inline>button{min-width:108px}
.safe-keys{gap:5px}
.sk{background:#f7f9fa;border-color:#dce5e7;color:#526870}
.sk b{color:#29434c}
.sk.ok{border-color:#b9ddcf}
.sk.ok b{color:#147754}
.sk.bad{border-color:#e8c1bf}
.sk.bad b{color:#b83232}
.sk.warn{border-color:#e8d8b7}
.sk.warn b{color:#875900}
.cam{border-color:#253a42;background:#071116}
.camwrap{border-radius:10px}
.uscell,.pcell{background:#f7f9fa;border-color:#dce5e7;color:#526870}
.uscell b,.pcell b{color:#203a44}
.uscell.warn{background:#fff6e2;border-color:#e6c982;color:#875900}
.uscell.warn b{color:#875900}
.uscell.danger{background:#fff0ef;border-color:#e4a6a2;color:#a93232}
.uscell.danger b{color:#b83232}
#blindbar{background:#f7f9fa;border-color:#dce5e7;color:#526870}
#blindbar.warn{background:#fff7e6;border-color:#e6c982;color:#795400}
#blindbar.danger{background:#fff0ef;border-color:#e4a6a2;color:#a93232}
.camrow input,.ipnum,.goalrow input,.modulegrid select,.mapopt select,
.dlgrow input,.sayrow textarea{background:#fff;border-color:#d2dfe2;color:#203a44}
.camrow input:focus,.ipnum:focus,.goalrow input:focus,.modulegrid select:focus,
.mapopt select:focus,.dlgrow input:focus,.sayrow textarea:focus{
  border-color:#299996;box-shadow:0 0 0 3px rgba(8,127,130,.1)}
.goalrow{gap:8px}
.note{background:#f6f9fa;border-color:#e0e8e9;color:#596f77}
.small{color:#6b7d83}
#err:not(:empty){display:block;color:#9d3533;background:#fff1f0;
  border:1px solid #edc9c6;border-radius:8px;padding:8px 10px;font-size:12px}
.ipbox{background:#f7f9fa;border-color:#dce5e7}
.ipnum,.ipsel{background:#fff;border-color:#d2dfe2;color:#203a44}
.ipbtn{background:#f4f7f8;border-color:#d2dfe2;color:#29434c}
.ipbtn:hover{background:#eaf2f3;border-color:#a9c5c9}
.modulegrid label{background:#f7f9fa;border-color:#dce5e7}
.modereq th,.modereq td{border-color:#e0e8e9}
.modereq th{color:#60747c}
.modereq td b{color:#29434c}
.vlog .row{border-color:#e0e8e9}
.vlog .row.cmd .said{color:#176b68}
.vlog .row.say .said{color:#795400}
.health .hitem{background:#f8fafb;border-color:#e0e8e9}
.hbadge.ok{color:#147754;border-color:#b9ddcf;background:#eff9f5}
.hbadge.stale{color:#875900;border-color:#e8d8b7;background:#fff9eb}
.hbadge.down{color:#b83232;border-color:#e8c1bf;background:#fff4f3}
.poirow:hover{background:#f2f7f7}
.poirow.sel{background:#eaf5f3;border-color:#9bc9c3}
.poiact button{background:#f6f8f9;border-color:#d7e1e4;color:#29434c}
.vstate{background:#f7f9fa;border-color:#dce5e7}
.vstate.awake{background:#fff8e9}
.vstate.cmd{background:#eff9f4}
.micbar .track{background:#eef3f4;border-color:#d7e1e4}
.dlgmask{background:rgba(22,39,45,.4)}
.dlgbox{background:#fff;border-color:#d7e1e4;box-shadow:0 16px 48px rgba(22,39,45,.2)}
.dlgrow input:focus{border-color:#299996;background:#fff}
.dlgcoord{color:#526870}
.dlgf .ghost{background:#f4f7f8;border-color:#d7e1e4;color:#29434c}
.dlgf .go{background:#087f82;border-color:#087f82}
#voicebar{background:#f1f8f7;border-color:#8bc9c2;box-shadow:0 8px 24px rgba(24,52,62,.14)}
#voicebar .said{color:#203a44}
#voicebar .act{background:#fff;border-color:#8bc9c2;color:#176b68}
pre{color:#526870}
@media(min-width:1080px){
  main{display:grid;grid-template-columns:minmax(0,.98fr) minmax(0,1.02fr);
    align-items:start;gap:24px}
  .workspace-column{display:flex;flex-direction:column;gap:20px}
  .control-stack{grid-column:1}
  .view-stack{grid-column:2}
  .control-stack>.group[data-g=drive],.view-stack>.group[data-g=view]{
    flex:initial;display:flex;flex-direction:column}
  .control-stack>.group[data-g=drive]>.row.c3,
  .view-stack>.group[data-g=view]>.row.vision{flex:initial}
  .view-stack>.group[data-g=view]>.row.vision>.card:first-child{height:auto}
  .group[data-g=drive] .row.c3{grid-template-columns:repeat(2,minmax(0,1fr))}
  .group[data-g=drive] .row.c3>.card:last-child{grid-column:1/-1}
  .group[data-g=view] .row.vision{grid-template-columns:minmax(0,1fr)}
  .group[data-g=view] .row.vision>.card:first-child{
    display:grid;grid-template-columns:minmax(0,1.35fr) minmax(190px,.9fr);
    align-items:start}
  .group[data-g=view] .row.vision>.card:first-child>.camwrap{
    height:auto;min-height:0;align-self:start}
  .group[data-g=view] .row.vision>.card:first-child>.camwrap>.cam{
    height:auto;aspect-ratio:16/9}
  .group.collapsible[data-g=tele].collapsed,
  .group.collapsible[data-g=load].collapsed,
  .group.collapsible[data-g=sys].collapsed{
    padding:11px 15px;border:1px solid #dce5e7;border-radius:12px;
    background:#fff;box-shadow:0 2px 9px rgba(24,52,62,.035)}
}
@media(max-width:1079px){
  main{display:flex;flex-direction:column;gap:22px}
  .workspace-column{display:contents}
  .group[data-g=drive]{order:1}
  .group[data-g=view]{order:2}
  .group[data-g=tele]{order:3}
  .group[data-g=load]{order:4}
  .group[data-g=sys]{order:5}
  .row.vision{grid-template-columns:minmax(0,1fr)}
}
@media(max-width:700px){
  header{min-height:54px;padding:8px 12px}
  #topstrip{top:54px;padding:7px 10px}
  main{padding:16px 12px 28px;gap:20px}
  .card{padding:14px;border-radius:12px}
  .grouphd{font-size:14px}
  .row.c2,.split,.row.vision,.row.c3{grid-template-columns:minmax(0,1fr)}
  .row.c3>.card:last-child{grid-column:auto}
  .safe-inline{align-items:stretch}
  .safe-keys{margin-left:0}
}
</style></head><body>
<header><div id="dot" class="bad"></div><b>Cerberus</b><span id="conn" class="badge">连接中…</span>
<span style="flex:1"></span><a class="badge" href="/m"
 style="text-decoration:none;color:var(--dim)">手机版</a><span id="mode" class="badge">模式 —</span></header>
<div id="topstrip">
 <span class="ts" id="ts-mode"><span class="lbl">模式</span><b>—</b></span>
 <span class="sep"></span>
 <span class="ts" id="ts-estop"><span class="lbl">急停</span><b>—</b></span>
 <span class="sep"></span>
 <span class="ts" id="ts-batt"><span class="lbl">电池</span><b>—</b></span>
 <span class="sep"></span>
 <span class="ts" id="ts-vel"><span class="lbl">速度</span><b>—</b></span>
 <span class="sep"></span>
 <span class="ts" id="ts-scan"><span class="lbl">雷达</span><b>—</b></span>
 <span class="sep"></span>
 <span class="ts" id="ts-health"><span class="lbl">功能</span><b>—</b></span>
 <span class="sp"></span>
 <span class="ts" id="ts-cpu"><span class="lbl">CPU</span><b>—</b></span>
 <span class="ts" id="ts-temp"><span class="lbl">温度</span><b>—</b></span>
</div>
<div id="voicebar"><span class="mic">🎤</span><span class="said"></span>
<span class="arrow">→</span><span class="act"></span></div>
<main>
 <div class="workspace-column control-stack">
 <section class="group collapsible" data-g="drive" data-open="1">
  <h2 class="grouphd" onclick="toggleGroup(this)">驾驶控制<span class="gsum" hidden></span></h2>
  <div class="row c3">
   <section class="card"><h2>任务模式</h2>
    <div class="modes" id="modes">
     <button data-mode="follow">跟随<span class="sub">视觉跟人</span></button>
     <button data-mode="waypoint">目标点<span class="sub">导航到坐标</span></button>
     <button data-mode="teleop">人工接管<span class="sub">WASD 遥控</span></button>
     <button data-mode="idle">空闲<span class="sub">松手刹静止</span></button>
     <button data-mode="estop">软急停<span class="sub">拒绝速度</span></button>
    </div>
    <div class="goalrow" style="margin-top:12px">
     <input id="gx" value="1.0" placeholder="前 X (米)">
     <input id="gy" value="0.0" placeholder="左 Y (米)">
     <!-- 朝向留空 = 到点后保持行进方向（车直着走到点上，末端不转身）。
          填数字 = 强制车头朝该角度（deg），车可能会绕着走到位。 -->
     <input id="gyaw" value="" placeholder="朝向° 空=行进方向">
    </div>
    <div style="display:flex;gap:8px">
     <button onclick="sendGoal()">下发目标</button>
     <button onclick="cmd('nav.cancel')">取消导航</button>
    </div>
   </section>
   <section class="card"><h2>人工控制</h2>
    <div class="pad">
     <span></span><button data-t="f">W<span class="ar">▲</span></button><span></span>
     <button data-t="l">A<span class="ar">◀</span></button><button data-t="s">■<span class="ar">空格</span></button><button data-t="r">D<span class="ar">▶</span></button>
     <span></span><button data-t="b">S<span class="ar">▼</span></button><span></span>
    </div>
    <div class="spd">
     <label>前进速度 <output id="vV">0.18</output> m/s
      <input type="range" id="rngV" min="0.05" max="0.30" step="0.01" value="0.18"></label>
     <label>转向速度 <output id="vW">0.80</output> rad/s
      <input type="range" id="rngW" min="0.10" max="0.80" step="0.05" value="0.80"></label>
    </div>
    <div class="hint"><kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd><span>按住走，松开停；方向键同效</span></div>
    <div id="tvin"><span>发送 <b id="tvvx">0.00</b> m/s</span><span>转向 <b id="tvwz">0.00</b> rad/s</span><span id="tvst">就绪</span></div>
   </section>
   <section class="card safecard"><h2>安全</h2>
    <div class="safe-inline">
     <button class="stop" onclick="cmd('safety.estop')">急停</button>
     <button onclick="cmd('safety.clear_estop')">解除急停</button>
     <div class="safe-keys">
      <span class="sk" id="sk-chassis">底盘 <b>—</b></span>
      <span class="sk" id="sk-lidar">雷达看门狗 <b>—</b></span>
      <span class="sk" id="sk-cmd">速度源 <b>—</b></span>
     </div>
    </div>
    <pre id="err"></pre>
   </section>
  </div>
 </section>
 <section class="group collapsible" data-g="sys" data-open="0">
  <h2 class="grouphd" onclick="toggleGroup(this)">系统<span class="gsum" hidden></span></h2>
  <div class="row c2">
   <section class="card"><h2>系统总览</h2>
    <div class="kv" id="sys"></div>
    <button style="margin-top:8px" onclick="loadSystem(true)">刷新清单</button>
    <details><summary style="cursor:pointer;font-size:12px;color:var(--dim);margin-top:8px">节点 / 话题 / 服务</summary>
     <pre id="syslist" style="max-height:260px"></pre></details>
   </section>
   <section class="card"><h2>回执 / 事件</h2><pre id="log"></pre></section>
  </div>
 </section>
 </div>
 <div class="workspace-column view-stack">
 <section class="group collapsible" data-g="view" data-open="1">
  <h2 class="grouphd" onclick="toggleGroup(this)">视野<span class="gsum" hidden></span></h2>
  <div class="row c2 vision">
   <section class="card"><h2>视频</h2>
    <div class="camwrap">
     <canvas class="cam" id="camcv" width="320" height="240"></canvas>
     <canvas class="ovl" id="camovl"></canvas>
    </div>
    <div id="camstate" style="font:12px ui-monospace,monospace;color:var(--dim);margin-top:4px">未连接</div>
    <div id="blindbar">四周：等待雷达数据…</div>
    <div class="usbar">
     <div class="uscell" id="usL">左前 45°<b>—</b></div>
     <div class="uscell" id="usC">正前<b>—</b></div>
     <div class="uscell" id="usR">右前 45°<b>—</b></div>
    </div>
    <div class="camquality" style="display:flex;gap:6px;margin-top:8px">
     <button id="q_low" style="margin:0" onclick="setCam('low')">流畅 240p8</button>
     <button id="q_mid" style="margin:0" onclick="setCam('mid')">标准 360p12</button>
     <button id="q_high" style="margin:0" onclick="setCam('high')">高清 480p20</button>
    </div>
    <!-- 位姿速览：现场遥控时「车在哪、朝哪、走多快」是最常看的数据，
         原来这些只出现在折叠起来的「遥测」里，等于看不见。 -->
    <div class="posebar" id="posebar">
     <div class="pcell"><span class="plbl">位置 map</span>
      <b id="pb-xy">—</b></div>
     <div class="pcell"><span class="plbl">朝向</span>
      <b id="pb-yaw">—</b></div>
     <div class="pcell"><span class="plbl">当前速度</span>
      <b id="pb-vel">—</b></div>
     <div class="pcell"><span class="plbl">最近目标</span>
      <b id="pb-goal">—</b></div>
    </div>
    <div class="camrow">
     <input id="camurl" value="">
     <button onclick="camReconnect()">重连</button>
    </div>
    <details class="camhelp"><summary>传感器说明</summary>
     <pre class="note">画面外圈是 360° 激光的实时距离环（越红越近），车头方向朝上；上方三格是车头前脸的超声波，能抓到激光下限 0.1m 以内的贴脸距离。数据走探针 /scan.json，与视频链路互不影响，视频卡住时告警照常更新。</pre>
    </details>
   </section>
   <section class="group collapsible" data-g="map" data-open="0">
    <h2 class="grouphd" onclick="toggleGroup(this)">建图与地图<span class="gsum" hidden></span></h2>
    <section class="card"><h2>建图工作区</h2>
    <div class="mapopt">
     <select id="mapBackend" style="flex:1;padding:8px;border-radius:8px;border:1px solid #2d3446;background:#11151d;color:var(--fg)">
      <option value="slam_toolbox">slam_toolbox（可保存/定位）</option>
      <option value="cartographer">cartographer（畸变更好）</option>
     </select>
     <label style="font-size:12px;color:var(--dim);display:flex;align-items:center;gap:4px">
      <input type="checkbox" id="mapTask" checked>遥控</label>
     <label style="font-size:12px;color:var(--dim);display:flex;align-items:center;gap:4px" title="车自己按未探索边界(frontier)建图：额外拉起 Nav2，任务层固定 waypoint，探完原地停车等你点保存。只支持 slam_toolbox">
      <input type="checkbox" id="mapExplore">自主探索</label>
     <label style="font-size:12px;color:var(--dim);display:flex;align-items:center;gap:4px" title="建图会先停开机自启的整机栈(cerberus-stack)，停止建图后自动拉起">
      <input type="checkbox" id="mapRestore">建图后恢复整机栈</label>
    </div>
    <div style="display:flex;gap:8px">
     <button class="go" id="mapStart" onclick="mapStart()">开始建图</button>
     <button class="stop" id="mapStop" onclick="mapStop()">停止建图</button>
    </div>
    <div id="mapstat" style="font:12px/1.5 ui-monospace,monospace;color:var(--dim);margin:8px 0"></div>
    <div class="camrow"><input id="saveName" placeholder="地图名 room_1122_1530"><button onclick="saveMap()">保存</button></div>
    <div id="mapwrap" style="position:relative;margin-top:8px;line-height:0">
     <img id="mapcv" alt="暂无地图" style="width:100%;border-radius:10px;background:#0a0c11;display:block;aspect-ratio:4/3;object-fit:contain;border:1px solid var(--line);cursor:crosshair" src="">
     <div id="mapcardmark" style="position:absolute;display:none;width:12px;height:12px;margin:-6px 0 0 -6px;border:2px solid #ffc83c;border-radius:50%;box-shadow:0 0 0 1px #000;pointer-events:none"></div>
     <canvas id="mappoi" style="position:absolute;left:0;top:0;width:100%;height:100%;pointer-events:none"></canvas>
     <canvas id="mapip" style="position:absolute;left:0;top:0;width:100%;height:100%;pointer-events:none"></canvas>
     <canvas id="maprobot" style="position:absolute;left:0;top:0;width:100%;height:100%;pointer-events:none"></canvas>
    </div>
    <div id="mapcardpos" style="font:12px/1.6 ui-monospace,monospace;color:var(--dim);margin:4px 0">在图上移动读坐标，点击锁定；双击放大</div>
    <div style="display:flex;gap:6px;flex-wrap:wrap;margin-bottom:6px">
     <button style="width:auto;padding:3px 8px;margin:0;font-size:12px" onclick="mapCardToGoal()">填入导航目标</button>
     <button style="width:auto;padding:3px 8px;margin:0;font-size:12px" onclick="mapCardToInitPose()">填入初始位姿</button>
     <button style="width:auto;padding:3px 8px;margin:0;font-size:12px" onclick="openMapBig()">全屏</button>
    </div>
    <div class="poihd">
      <span class="poiht">点位</span>
      <button class="poiadd" onclick="poiStartAdd()" title="先在图上点位置，再点这里加名字">＋ 加点位</button>
      <button onclick="poiReload()" title="从车端重新读取">↻</button>
    </div>
    <div id="poilist"></div>
    <pre id="maplist" style="max-height:140px"></pre>
    <div class="ipbox">
      <div class="iprow">
        <span class="iplbl">初始位姿</span>
        <input id="ipX" type="number" step="0.01" placeholder="X" class="ipnum">
        <input id="ipY" type="number" step="0.01" placeholder="Y" class="ipnum">
      </div>
      <div class="iprow">
        <span class="iplbl">朝向</span>
        <input id="ipYaw" type="number" step="1" placeholder="朝向°" class="ipnum" style="flex:1">
        <button class="ipbtn" onclick="ipYawStep(-5)" title="逆时针 5°">↺5°</button>
        <button class="ipbtn" onclick="ipYawStep(5)" title="顺时针 5°">↻5°</button>
        <button class="ipbtn" onclick="ipYawTowardRobot()" title="让车头朝向车当前位置的反方向（通常朝路外）">朝车</button>
        <button class="ipbtn" onclick="ipYawFromOdom()" title="取里程计当前实际朝向">用里程计</button>
      </div>
      <div id="ipnudge">
        <div class="iprow">
          <span class="iplbl">微调</span>
          <div class="ipad">
            <button class="ipbtn ipwd" data-d="-1,-1" title="左上一格">↖</button>
            <button class="ipbtn ipwd" data-d="0,-1" title="向上一格">↑</button>
            <button class="ipbtn ipwd" data-d="1,-1" title="右上一格">↗</button>
            <button class="ipbtn ipwd" data-d="-1,0" title="向左一格">←</button>
            <span class="ipgap"></span>
            <button class="ipbtn ipwd" data-d="1,0" title="向右一格">→</button>
            <button class="ipbtn ipwd" data-d="-1,1" title="左下一格">↙</button>
            <button class="ipbtn ipwd" data-d="0,1" title="向下一格">↓</button>
            <button class="ipbtn ipwd" data-d="1,1" title="右下一格">↘</button>
          </div>
          <span class="iplbl" style="margin-left:4px">步长</span>
          <select id="ipStep" class="ipsel">
            <option value="1">1 格 (0.05m)</option>
            <option value="2" selected>2 格 (0.10m)</option>
            <option value="10">10 格 (0.50m)</option>
          </select>
        </div>
      </div>
      <div class="iprow ipact">
        <button class="ipbtn" onclick="ipArmNextClick()" title="点一下地图，把位置放过去">图上选点</button>
        <button class="ipbtn" onclick="ipFillCurrent()" title="用探针当前的 map 位姿">填当前</button>
        <button class="ipgo" id="ipSendBtn" onclick="ipSend()">下发初始位姿</button>
      </div>
      <div class="small">点地图取位置 → 方向键/微调盘精调（1 格 = 1 个地图像素）→ 调朝向 → 下发。拖图上的黄箭头也能直接转朝向。</div>
    </div>
   </section>
   <div id="poiDlg" class="dlgmask">
    <div class="dlgbox">
     <div class="dlghd"><span id="poiDlgTitle">新增点位</span>
      <span class="dlgx" onclick="poiDlgClose()">×</span></div>
     <div class="dlgrow"><label>名称</label>
      <input id="poiName" placeholder="柜台" maxlength="32"></div>
     <div class="dlgrow"><label>语音别名</label>
      <input id="poiAlias" placeholder="前台 收银台（空格分隔，可留空）"></div>
     <div class="dlgrow"><label>位置</label>
      <span id="poiCoord" class="dlgcoord">—</span></div>
     <div class="dlgf" >
      <button class="ghost" onclick="poiDlgClose()">取消</button>
      <button class="go" onclick="poiDlgOk()">保存</button>
     </div>
    </div>
   </div>
   </section>
  </div>
 </section>
 <section class="group collapsible" data-g="tele" data-open="0">
  <h2 class="grouphd" onclick="toggleGroup(this)">遥测与语音<span class="gsum" hidden></span></h2>
  <div class="row c2">
   <section class="card"><h2>语音助手</h2>
    <div class="vstate idle" id="vstate">
     <span class="lamp"></span><span class="txt" id="vstatetxt">待唤醒</span>
     <span class="cd" id="vcd"></span>
    </div>
    <div class="micbar">
     <div class="row"><span>麦克风 <b id="micrms">—</b></span><span id="micinfo">等待电平…</span></div>
     <div class="track"><div class="fill" id="micfill"></div><div class="peak" id="micpeak" style="left:0"></div></div>
    </div>
    <div class="vlog" id="vlog"><div class="empty">说「乐乐」唤醒，再下指令</div></div>
    <div class="sayrow">
     <textarea id="saytext" rows="3" maxlength="200"
            placeholder="输入要车上喇叭念的话（Enter 发送，Shift+Enter 换行）"
            onkeydown="if(event.key==='Enter'&&!event.shiftKey){event.preventDefault();sendSay();}"></textarea>
     <div class="sayact">
      <span class="cnt" id="saycnt">0/200</span>
      <button id="saybtn" onclick="sendSay()">播报</button>
     </div>
    </div>
    <pre class="note">先喊「乐乐」，听到「乐乐在呢」后 6 秒内说指令才执行（跟随/停止/急停/接管/导航）。窗口外的话只记录不动作。上面输入框可让人工直接接管喇叭说话（急停/接管期间也能用）。</pre>
   </section>
   <section class="card"><h2>状态</h2><div class="kv" id="tele"></div></section>
  </div>
 </section>
 <section class="group collapsible" data-g="load" data-open="0">
  <h2 class="grouphd" onclick="toggleGroup(this)">整机与负载<span class="gsum" hidden></span></h2>
  <div class="split">
   <section class="card"><h2>功能健康</h2>
    <div class="hsum" id="hsum">
     <span class="hbadge" id="hbadge">检测中…</span>
     <span style="color:var(--dim);font-size:11px" id="hhint"></span>
    </div>
    <div class="health" id="health"></div>
    <pre class="note">绿灯=正在出数据；黄灯=曾经有但已经停了；红灯=没起来。
“未启用”是灰灯，不算故障。语音只在喊唤醒词时才有数据，安静时它显示“节点在线”就是正常的。</pre>
   </section>
  </div>
  <div class="split">
   <section class="card"><h2>模块开关</h2>
    <div id="stackstat" class="kv" style="margin-bottom:10px"></div>
    <div class="modulegrid">
     <label><input type="checkbox" id="mod_camera">相机</label>
     <label><input type="checkbox" id="mod_lidar">激光雷达</label>
     <label><input type="checkbox" id="mod_vision">视觉</label>
     <label><input type="checkbox" id="mod_navigation">导航</label>
     <select id="bootMode" aria-label="上电任务模式">
      <option value="idle">上电后空闲</option><option value="follow">上电后跟随</option>
     </select>
     <select id="followMode" aria-label="跟随避障方式">
      <option value="global">跟随：全局(Nav2绕障)</option><option value="local">跟随：局部(省CPU)</option>
     </select>
    </div>
    <button class="go" id="applyModules" onclick="applyModules()">应用负载设置</button>
    <button onclick="lowLoadTeleop()">低负载遥控（保留视频）</button>
    <div style="display:flex;gap:8px">
     <button onclick="startStack()">启动整机</button>
     <button class="stop" onclick="stopStack()">停止整机</button>
    </div>
   </section>
   <section class="card"><h2>各模式刚需参考</h2>
    <table class="modereq" aria-label="各模式刚需模块参考">
     <thead><tr><th>模式</th><th>刚需模块</th><th>说明</th></tr></thead>
     <tbody>
      <tr><td><b>跟随</b></td><td><span class="need">相机＋视觉＋雷达</span></td>
       <td>视觉认人、雷达测距缺一不可。<span class="opt">「全局」再加导航(Nav2 绕障，CPU 重)；「局部」不用导航。</span></td></tr>
      <tr><td><b>目标点</b></td><td><span class="need">导航＋雷达</span></td>
       <td>Nav2 点到点，需先有地图并完成定位。</td></tr>
      <tr><td><b>人工接管</b></td><td><span class="none">无（底盘即可）</span></td>
       <td>网页 WASD 直接发速度。<span class="opt">想同时看画面再开相机＋视觉。</span></td></tr>
      <tr><td><b>空闲</b></td><td><span class="none">无</span></td>
       <td>松手刹静止，可全关最省载。</td></tr>
      <tr><td><b>软急停</b></td><td><span class="none">无</span></td>
       <td>拒绝一切速度。</td></tr>
     </tbody>
    </table>
    <pre class="note">应用设置会重启整机。关闭雷达必须关闭导航；跟随启动要求相机、视觉、雷达开启。跟随选"全局"会额外起 Nav2（CPU 重），选"局部"只靠深度+激光 P 控（省约 110% CPU）。模块勾选只管"起不起"，任务模式刚需见上表。</pre>
   </section>
  </div>
 </section>
 </div>
</main>
<script>
let teleopOn=false, timer=null, teleopEnableRequest=null, lastAckSeen='';
let lastEvtSeen=null, teleopFailAt=0, teleopFailMsg='';
// 语音：顶部横幅（voice_cmd 高亮）+ 语音卡片（状态灯/唤醒倒计时/识别记录）。
// events 是最近 N 条滚动缓存（含历史），用 ts 认新事件，避免每 500ms 轮询
// 把同一条重复弹/重复触发状态变迁。
let lastVoiceCmdTs=0, lastVoiceStateTs=0, voiceTimer=null, voiceCdTimer=null;
let voiceWindowEnd=0, voiceStateSeq=0;
function esc(s){return String(s==null?'':s).replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));}
function showVoice(events){
  // 1) 顶部横幅：最新 voice_cmd
  const vc=events.filter(e=>e&&e.kind==='voice_cmd').sort((a,b)=>(b.ts||0)-(a.ts||0))[0];
  if(vc&&(vc.ts||0)>lastVoiceCmdTs){
    lastVoiceCmdTs=vc.ts||0;
    const bar=document.getElementById('voicebar');
    bar.querySelector('.said').textContent=vc.message||'（无文本）';
    bar.querySelector('.act').textContent=MODE_LABEL[vc.mode]||vc.mode||'已执行';
    bar.classList.add('show');
    if(voiceTimer)clearTimeout(voiceTimer);
    voiceTimer=setTimeout(()=>bar.classList.remove('show'),5000);
  }
  // 2) 状态灯：最新 voice_state
  const vs=events.filter(e=>e&&e.kind==='voice_state').sort((a,b)=>(b.ts||0)-(a.ts||0))[0];
  if(vs&&(vs.ts||0)>lastVoiceStateTs){
    lastVoiceStateTs=vs.ts||0;
    setVoiceState(vs.state,vs.window,vs.mode);
  }
  // 3) 识别记录
  renderVoiceLog(events);
}
function setVoiceState(state,win,mode){
  const seq=++voiceStateSeq;
  const box=document.getElementById('vstate'), txt=document.getElementById('vstatetxt'), cd=document.getElementById('vcd');
  box.classList.remove('idle','awake','cmd');
  if(state==='awake'){
    box.classList.add('awake'); txt.textContent='聆听指令中…';
    voiceWindowEnd=Date.now()+(win||6)*1000; startCountdown();
  }else if(state==='cmd'){
    box.classList.add('cmd'); txt.textContent='已执行：'+(MODE_LABEL[mode]||mode||'');
    voiceWindowEnd=0; stopCountdown(); cd.textContent='';
    setTimeout(()=>{if(seq===voiceStateSeq)resetVoiceIdle();},2500);
  }else{ resetVoiceIdle(); }
}
function resetVoiceIdle(){
  const box=document.getElementById('vstate');
  box.classList.remove('awake','cmd'); box.classList.add('idle');
  document.getElementById('vstatetxt').textContent='待唤醒';
  document.getElementById('vcd').textContent='';
  voiceWindowEnd=0; stopCountdown();
}
function startCountdown(){
  if(voiceCdTimer)clearInterval(voiceCdTimer);
  voiceCdTimer=setInterval(()=>{
    const left=(voiceWindowEnd-Date.now())/1000;
    if(left<=0){resetVoiceIdle();return;}
    document.getElementById('vcd').textContent=left.toFixed(1)+'s';
  },100);
}
function stopCountdown(){if(voiceCdTimer){clearInterval(voiceCdTimer);voiceCdTimer=null;}}
function renderVoiceLog(events){
  const log=document.getElementById('vlog');
  const rows=events.filter(e=>e&&(e.kind==='voice'||e.kind==='voice_cmd'||e.kind==='voice_reply'||e.kind==='voice_say'))
    .sort((a,b)=>(a.ts||0)-(b.ts||0)).slice(-14);
  if(!rows.length){log.innerHTML='<div class="empty">说「乐乐」唤醒，再下指令</div>';return;}
  log.innerHTML=rows.map(e=>{
    const d=new Date((e.ts||0)*1000);
    const p=n=>String(n).padStart(2,'0');
    const hh=p(d.getHours())+':'+p(d.getMinutes())+':'+p(d.getSeconds());
    if(e.kind==='voice_cmd'){
      return `<div class="row cmd"><span class="t">${hh}</span><span class="said">${esc(e.message)}</span><span class="badge">${MODE_LABEL[e.mode]||e.mode||'执行'}</span></div>`;
    }
    if(e.kind==='voice_reply'){
      const off=e.source==='offline';
      const web=e.source==='web';
      const tag=off?'⚠ 离线兜底':(web?'🖐 人工播报':'☁ 乐乐');
      return `<div class="row reply${off?' offline':''}"><span class="bubble">${esc(e.message)}<span class="src">${tag}${e.audio?' · 已播报':' · 播放失败'}</span></span></div>`;
    }
    if(e.kind==='voice_say'){
      return `<div class="row say"><span class="t">${hh}</span><span class="said">🖐 ${esc(e.message)}</span></div>`;
    }
    return `<div class="row"><span class="t">${hh}</span><span class="said">${esc(e.message)}</span></div>`;
  }).join('');
}
// 人工播报：网页输入 -> MQTT voice.say -> 车上 TTS 念出来。
// 按钮在请求期间禁用，避免连点把播报队列堆满（桥上队列上限 4 条）。
// 字数计数与 textarea 联动：超 180 字变黄提示快到后端上限（200）。
(function(){
  const ta=document.getElementById('saytext'), cnt=document.getElementById('saycnt');
  if(!ta||!cnt)return;
  const upd=()=>{
    const n=(ta.value||'').length;
    cnt.textContent=n+'/200';
    cnt.style.color=n>180?'var(--warn)':'var(--dim)';
  };
  ta.addEventListener('input',upd);
  upd();
})();
async function sendSay(){
  const inp=document.getElementById('saytext'), btn=document.getElementById('saybtn');
  const text=(inp.value||'').trim();
  if(!text)return;
  btn.disabled=true; btn.textContent='发送中…';
  try{
    // post() 内部已经解析并处理了 ok=false 的报错，这里只关心成功与否
    const j=await post('/api/command',{command_type:'voice.say',payload:{text:text}});
    if(j&&j.ok){
      inp.value='';
      const cnt=document.getElementById('saycnt');
      if(cnt){cnt.textContent='0/200';cnt.style.color='var(--dim)';}
    }
  }catch(e){
    document.getElementById('err').textContent='播报请求失败：'+e;
  }finally{
    btn.disabled=false; btn.textContent='播报';
  }
}
let moduleState={use_camera:true,use_lidar:true,use_vision:true,use_navigation:true,task_mode:'idle',follow_force_nav2:true};
let hardwareEstop=false;
// 最近一次 /api/state 的 telemetry，供顶栏与健康看板共用。
// 两处轮询频率不同（500ms / 3s），共用一份避免顶栏数字来回跳。
let STATE_TELE=null;
// 当前按下的动作集合：支持 W+D 这类“边走边转”，
// 用 Set 而不是单个 active，否则同时按两个键会互相抵消。
const held=new Set();
let V=0.18, W=0.8;   // 人工控制速度，由滑块实时改写
async function cmd(t,p){
  if(hardwareEstop&&!['safety.estop','safety.clear_estop'].includes(t)){
    document.getElementById('err').textContent='底盘硬件急停仍锁存，解除前不发送运动命令';return;
  }
  await post('/api/command',{command_type:t,payload:p||{}});
}
async function post(url,body){const r=await fetch(url,{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify(body)});const j=await r.json().catch(()=>({}));if(!j.ok){document.getElementById('err').textContent=j.message||'发送失败';}return j;}
async function sendGoal(){
  const x=parseFloat(document.getElementById('gx').value);
  const y=parseFloat(document.getElementById('gy').value);
  if(!isFinite(x)||!isFinite(y)){document.getElementById('err').textContent='x/y 必须是数字';return;}
  // 朝向留空时【不传】yaw_deg：车端用「车->目标点」的方位角推断，
  // 车会直着走到点上。注意传 0 不等于"不要求朝向"，那是硬要求朝正东，
  // 会逼车绕一大圈再转回来（min_vel_x=0，不能倒车）。
  const raw=document.getElementById('gyaw').value.trim();
  const p={x:x,y:y,frame_id:'map'};
  if(raw!==''){const yaw=parseFloat(raw);if(isFinite(yaw))p.yaw_deg=yaw;}
  await cmd('nav.goto_indoor',p);
}
// 等车端对某个 msg_id 的回执。发布成功只说明消息进了 broker，
// 不代表 remote_bridge 收到并接受——必须看 ack。
async function waitAck(msgId,timeoutMs){
  const t0=Date.now();
  while(Date.now()-t0<timeoutMs){
    try{
      const r=await fetch('/api/state',{cache:'no-store'});
      const s=await r.json();
      const a=(s.acks||[]).find(x=>x&&x.msg_id===msgId);
      if(a)return a;
    }catch(e){}
    await new Promise(z=>setTimeout(z,80));
  }
  return null;
}
function teleopFail(msg){
  teleopFailAt=Date.now();teleopFailMsg=msg;
  document.getElementById('err').textContent=msg;
  teleopOn=false;
}
async function enableTeleop(){
  // 失败后 1.5s 内不重试：否则按住键不放会每 100ms 打一次 enable
  if(Date.now()-teleopFailAt<1500){document.getElementById('err').textContent=teleopFailMsg;return false;}
  if(teleopEnableRequest)return teleopEnableRequest;
  teleopEnableRequest=(async()=>{
    let j;
    try{
      const r=await fetch('/api/command',{method:'POST',headers:{'content-type':'application/json'},
        body:JSON.stringify({command_type:'teleop.enable',payload:{}})});
      j=await r.json();
    }catch(e){j={ok:false,message:'面板未响应'};}
    if(!j.ok){teleopFail(j.message||'发送失败');return false;}
    // 【不能等回执再发帧】回执要等下轮 poll（500ms）才能读到，往返 0.5~1s；
    // 而车端 remote_bridge 的 teleop 看门狗只有 0.5s，等回执必然超时，
    // 第一帧到的时候已经被判 NEED_ENABLE —— 这就是"遥控按了没反应"。
    // MQTT 同一个 command topic 是有序的，enable 先入队，随后发的
    // teleop.cmd 一定排在它后面被处理，所以入队成功就可以直接发。
    teleopFailAt=0;teleopFailMsg='';
    teleopOn=true;
    // 回执只用来兜底报错，不阻塞发送
    waitAck(j.msg_id,1500).then(a=>{
      if(a&&!a.ok)teleopFail(a.message||('接管被拒绝('+(a.code||'?')+')'));
    }).catch(()=>{});
    return true;
  })();
  try{return await teleopEnableRequest;}finally{teleopEnableRequest=null;}
}
let teleSending=false, telePending=null;
async function tele(vx,wz){
  if(hardwareEstop){document.getElementById('err').textContent='底盘硬件急停仍锁存，解除前不发送运动命令';return;}
  // 不再单独发 teleop.enable 等回执：enable 由面板在 /api/teleop 里
  // 紧跟在本条命令之前发（ensure），一个请求搞定，与网络延迟无关。
  teleopOn=true;
  // 同一时刻最多一个请求在飞；只保留最新一帧（松手的 (0,0) 也是最新的）
  telePending={vx,wz,ensure:true};
  if(teleSending)return;
  teleSending=true;
  try{
    while(telePending){
      const p=telePending;telePending=null;
      await post('/api/teleop',p);
    }
  }finally{teleSending=false;}
}
// ---- 按键 -> 动作 ----
// 用 e.code 而不是 e.key：不依赖输入法/大小写/键盘布局，W 就是 W。
const KEYMAP={KeyW:'f',KeyS:'b',KeyA:'l',KeyD:'r',
              ArrowUp:'f',ArrowDown:'b',ArrowLeft:'l',ArrowRight:'r',Space:'s'};

function paintPad(){
  document.querySelectorAll('.pad button').forEach(b=>
    b.classList.toggle('on', held.has(b.dataset.t)));
}

function press(t){
  if(held.has(t)) return;
  held.add(t); paintPad();
  if(!timer){tick(); timer=setInterval(tick,100);}
}

function release(t){
  if(!held.delete(t)) return;
  paintPad();
  if(held.size===0) stopTimer();
}

function stopTimer(disable=true){
  if(timer){clearInterval(timer);timer=null;}
  held.clear(); paintPad();
  // 指示器只在 tick() 里更新，定时器一停就再也没人刷它，
  // 于是松手后 #tvst 会一直停在"接管中"、速度也停在最后值。
  document.getElementById('tvst').textContent='就绪';
  document.getElementById('tvvx').textContent='0.00';
  document.getElementById('tvwz').textContent='0.00';
  if(hardwareEstop){teleopOn=false;return;}
  if(!teleopOn&&!teleopEnableRequest)return;
  const zero=tele(0,0).catch(()=>{});
  if(disable){zero.finally(()=>{
    if(teleopOn)post('/api/command',{command_type:'teleop.disable',payload:{}});
    teleopOn=false;
  });}
}

// 速度滑块：拖动即时改写 V/W，并同步 output 显示。
// 上限 0.30 m/s / 0.80 rad/s 与 remote_bridge 的 teleop_max_* 一致，
// 再高也会被车端夹掉，滑块封顶免得用户以为能更快。
function bindSpeed(id, out, apply){
  const el=document.getElementById(id), o=document.getElementById(out);
  const sync=()=>{const v=parseFloat(el.value); apply(v); o.textContent=v.toFixed(2);};
  el.addEventListener('input',sync); sync();
}
bindSpeed('rngV','vV',v=>V=v);
bindSpeed('rngW','vW',v=>W=v);

function tick(){
  // 空格优先：按下就是停，不与 W/A/D 叠加
  const vx = held.has('s') ? 0 : (held.has('f')?V:0) + (held.has('b')?-V*0.5:0);
  let wz = held.has('s') ? 0 : (held.has('l')?W:0) + (held.has('r')?-W:0);
  // 倒车时方向盘左打，车尾向左；不取反的话「左+后」会让车尾往右摆，
  // 现场看起来就是「按左下却往右下转」。
  if(vx<0)wz=-wz;
  document.getElementById('tvvx').textContent=vx.toFixed(2);
  document.getElementById('tvwz').textContent=wz.toFixed(2);
  document.getElementById('tvst').textContent=teleopOn?'接管中':'待发送';
  tele(vx,wz);
}

document.querySelectorAll('.pad button').forEach(btn=>{
  const t=btn.dataset.t;
  btn.addEventListener('pointerdown',e=>{e.preventDefault();btn.setPointerCapture?.(e.pointerId);press(t);});
  ['pointerup','pointercancel'].forEach(ev=>btn.addEventListener(ev,()=>release(t)));
  // 鼠标滑出按钮也要松手（已捕获指针时 pointerleave 不会响）
  btn.addEventListener('lostpointercapture',()=>release(t));
});

document.addEventListener('keydown',e=>{
  const t=KEYMAP[e.code];
  if(!t) return;
  // 正在输入框里打字（改 x/y 坐标）时不能把 W/A/S/D 当成开车
  if(e.target && /^(INPUT|TEXTAREA|SELECT)$/.test(e.target.tagName)) return;
  e.preventDefault();
  if(e.repeat) return;          // 系统自动重复会每秒几十个，只认物理按下
  press(t);
});
document.addEventListener('keyup',e=>{const t=KEYMAP[e.code]; if(t) release(t);});
// 切标签页/失焦：键不会被 keyup 补发，必须松手，否则车会保持最后速度
document.addEventListener('visibilitychange',()=>{
  if(document.hidden){ stopTimer(); return; }
  // 回到前台：后台标签页的 setInterval 会被浏览器节流甚至冻结（Chrome 5 分钟后
  // 可降到 1 次/分钟），期间 panel 若重启过，画面会一直停在旧的"未连接"上。
  // 主动补一次刷新，省得用户以为链路挂了去手动 F5。
  poll(); refreshMap(); loadSystem(true);
});
window.addEventListener('blur',()=>stopTimer());
window.addEventListener('focus',()=>{ poll(); });
// 视频：自己用 fetch 读 MJPEG 流，只解最新一帧。
// 为什么不用 <img src="...mjpeg">：浏览器会持续缓冲，而且流断掉后还停在最后一帧，
// 看起来就像「车都开过去了画面还没到」。这里每轮只保留最后一张完整 JPEG，
// 积压的旧帧直接丢掉；断开或无新帧时自动重连，所以延迟始终有上界。
//
// 【2026-12-12 修黑屏】必须走同源反代 /cam，不能直连 :8090。
//
// 原来的写法是 `http://${location.hostname}:8090/stream?...`，
// 黑屏有两个原因，任一成立就全黑：
//   ① 面板在 8080、视频在 8090，跨端口 = 跨源。只要页面通过
//      HTTPS（或任何反向代理/端口转发/隧道）访问，:8090 这个
//      http 子资源就会被浏览器当混合内容或跨源拦掉，
//      console 里只留一行“加载失败”，界面上就是一个纯黑的框；
//   ② 手机版早就踩过同一个坑，第 3519 行注释写着
//      「HTTPS/PWA 下直连 http://:8090 会被混合内容拦成黑屏」，
//      当时只改了手机版，桌面版漏了。
// 改成 /cam（面板同源反代到本机 8090）后，协议/端口/源全部一致，
// 无论页面怎么访问都只有一条路径。
const CAM_PRESETS={
  low:'/cam?type=mjpeg&topic=/camera/color/image_raw&quality=45&width=320&height=240&fps=8',
  mid:'/cam?type=mjpeg&topic=/camera/color/image_raw&quality=55&width=480&height=360&fps=12',
  high:'/cam?type=mjpeg&topic=/camera/color/image_raw&quality=70&width=640&height=480&fps=20'};
let camKey='mid';
let camAbort=null, camRetry=null, camLastFrame=0, camDecoding=false, camPending=null;
function camStatus(t){
  const el=document.getElementById('camstate');
  if(el)el.textContent=t;
}
// 从后往前找字节序列，用来定位缓冲区里最后一张完整 JPEG
function camFindLast(arr,pat,from){
  const end=(from===undefined)?arr.length:from;
  for(let i=end-pat.length;i>=0;i--){
    let ok=true;
    for(let j=0;j<pat.length;j++){if(arr[i+j]!==pat[j]){ok=false;break;}}
    if(ok)return i;
  }
  return -1;
}
// 只解最新帧：解码期间新来的帧只更新 camPending，旧的直接被覆盖
function camDraw(bytes){
  camPending=bytes;
  if(camDecoding)return;
  camDecoding=true;
  (async()=>{
    while(camPending){
      const b=camPending; camPending=null;
      try{
        const bmp=await createImageBitmap(new Blob([b],{type:'image/jpeg'}));
        const cv=document.getElementById('camcv');
        if(!cv)return;
        if(cv.width!==bmp.width||cv.height!==bmp.height){cv.width=bmp.width;cv.height=bmp.height;}
        cv.getContext('2d').drawImage(bmp,0,0);
        camLastFrame=Date.now();
        // 只在视频尺寸变化时重铺告警环。每帧都重画整圈是白烧 CPU：
        // 环的数据 150ms 才更新一次，重画 12 次画面一模一样。
        if(ovW!==bmp.width||ovH!==bmp.height){ovW=bmp.width;ovH=bmp.height;drawBlind();}
        if(bmp.close)bmp.close();
      }catch(e){}
    }
    camDecoding=false;
  })();
}
// ============ 四周盲区：360° 激光距离环 + 车头超声波 ============
// 数据来自探针 /scan.json（本地 HTTP，不走 MQTT 的 2s 遥测节流），
// 视频卡住时这里照常更新 —— 遥控最需要的正是"周围有没有东西"。
const BLIND_WARN=0.6, BLIND_DANGER=0.3;   // 米
const BLIND_MAX=2.0;                       // 环上最大量程，超出的画在最外圈淡色
let blindData=null, blindAt=0, blindTimer=null, blindBusy=false;
let ovW=0, ovH=0;   // overlay 上次按哪个尺寸画的

// 8 个方向的中文名与索引（索引 0 = 正前，逆时针，与 scan BINS 的角度顺序对应）
const DIR8=['前','左前','左','左后','后','右后','右','右前'];

function blindColor(d){
  if(d==null)return 'rgba(120,130,150,0.25)';
  if(d<BLIND_DANGER)return '#ef4444';
  if(d<BLIND_WARN)return '#f59e0b';
  if(d<1.0)return '#eab308';
  return 'rgba(120,130,150,0.55)';
}

// 把 bins 折成 8 个方向的最小值（环上的格子数通常远多于 8）
function blindSectors(bins,angleMin,angleMax){
  const n=bins.length; if(!n)return [];
  const span=(angleMax-angleMin)||(2*Math.PI);
  const out=new Array(8).fill(null);
  for(let i=0;i<n;i++){
    const v=bins[i]; if(v==null)continue;
    // 该格中心角，直接用 ROS 角度归一化：不能减去 angle_min，
    // 本雷达 angle_min=-pi，减掉等于把整圈方向旋转 180 度（右前会被报成左后）。
    // ROS 惯例：0=正前，逆时针为正（+pi/2 是左）。
    let a=angleMin+(i+0.5)/n*span;
    a=((a%(2*Math.PI))+2*Math.PI)%(2*Math.PI);
    const k=Math.round(a/(2*Math.PI)*8)%8;
    if(out[k]==null||v<out[k])out[k]=v;
  }
  return out;
}

function drawBlind(){
  const cv=document.getElementById('camcv'), ov=document.getElementById('camovl');
  if(!cv||!ov)return;
  // overlay 尺寸跟随视频画布的真实像素，避免拉伸糊掉
  if(ov.width!==cv.width||ov.height!==cv.height){ov.width=cv.width;ov.height=cv.height;}
  ovW=cv.width; ovH=cv.height;
  const g=ov.getContext('2d');
  g.clearRect(0,0,ov.width,ov.height);
  if(!blindData)return;

  const W=ov.width,H=ov.height;
  const cx=W/2, cy=H/2;
  const R=Math.min(W,H)/2-6;          // 环半径
  const rin=R*0.78;                    // 环内边（画成有厚度的扇形带）

  const bins=blindData.bins||[];
  const n=bins.length;
  if(n){
    const span=(blindData.angle_max-blindData.angle_min)||(2*Math.PI);
    // 每个格子画一个扇形；车头朝上 = 角度 0 在 -90°，逆时针（角度增大往左）
    for(let i=0;i<n;i++){
      const v=bins[i];
      // bins 是从 angle_min 开始按增量排的，画的时候直接用绝对角度，
      // 不要再叠加任何偏移（旋转量与 blindSectors 保持一致）。
      const a0=blindData.angle_min+i/n*span;
      const a1=a0+span/n;
      g.beginPath();
      // canvas 角度顺时针为正，ROS 角度逆时针为正 => 取负
      g.arc(cx,cy,rin,-90*Math.PI/180-a1,-90*Math.PI/180-a0);
      g.arc(cx,cy,R,-90*Math.PI/180-a0,-90*Math.PI/180-a1,true);
      g.closePath();
      if(v==null){
        g.fillStyle='rgba(120,130,150,0.10)';
      }else{
        // 越近越红：把距离映射成透明度，近距离满不透明
        const d=Math.min(v,BLIND_MAX);
        const alpha=0.25+0.7*(1-d/BLIND_MAX);
        g.globalAlpha=Math.max(0.2,Math.min(0.95,alpha));
        g.fillStyle=blindColor(v);
      }
      g.fill();
      g.globalAlpha=1;
    }
  }

  // 车体（三角形，指向正前）
  g.beginPath();
  const bw=R*0.16, bl=R*0.26;
  g.moveTo(cx,cy-bl);
  g.lineTo(cx-bw,cy+bl);
  g.lineTo(cx+bw,cy+bl);
  g.closePath();
  g.fillStyle='rgba(56,189,248,0.85)';
  g.fill();
  g.strokeStyle='rgba(255,255,255,0.8)';
  g.lineWidth=Math.max(1,W/320);
  g.stroke();

  // 8 个方向的距离文字，只标有读数的
  const secs=blindSectors(bins,blindData.angle_min,blindData.angle_max);
  g.font=`600 ${Math.max(9,Math.round(W/32))}px ui-monospace,monospace`;
  g.textAlign='center'; g.textBaseline='middle';
  for(let k=0;k<8;k++){
    const d=secs[k]; if(d==null)continue;
    if(d>BLIND_MAX*1.6)continue;      // 太远的不标，避免糊一圈
    const ang=-Math.PI/2 - k/8*2*Math.PI;   // k=0 正前(上)，逆时针
    const rr=R*0.52;
    const x=cx+Math.cos(ang)*rr, y=cy+Math.sin(ang)*rr;
    g.fillStyle='rgba(0,0,0,0.55)';
    g.fillText(d.toFixed(1),x,y+0.5);
    g.fillStyle=blindColor(d);
    g.fillText(d.toFixed(1),x,y);
  }
}

function blindUpdate(){
  if(!blindData)return;
  const secs=blindSectors(blindData.bins||[],blindData.angle_min,blindData.angle_max);
  const bar=document.getElementById('blindbar');
  const named=[];
  let worst=null,worstK=-1;
  for(let k=0;k<8;k++){
    if(secs[k]!=null&&(worst==null||secs[k]<worst)){worst=secs[k];worstK=k;}
  }
  if(bar){
    if(!blindData.fresh){
      bar.className='';
      bar.innerHTML='四周：<b>雷达无数据</b>（'+((blindData.age_s==null)?'从未收到':blindData.age_s+'s 前')+'）';
    }else if(worst==null){
      bar.className='';
      bar.innerHTML='四周：2m 内无遮挡';
    }else{
      // 最近的两三个方向列出来，遥控时最想知道"哪边近"
      const order=secs.map((d,k)=>[k,d]).filter(x=>x[1]!=null)
                      .sort((a,b)=>a[1]-b[1]).slice(0,3);
      const txt=order.map(([k,d])=>DIR8[k]+' '+d.toFixed(2)+'m').join('   ');
      bar.className=(worst<BLIND_DANGER)?'danger':(worst<BLIND_WARN?'warn':'');
      bar.innerHTML='四周最近：<b>'+txt+'</b>';
    }
  }
  // 车头三路超声波
  const us=blindData.ultrasonic||[];
  const ids=['usL','usC','usR'];
  for(let i=0;i<3;i++){
    const el=document.getElementById(ids[i]); if(!el)continue;
    const b=el.querySelector('b');
    const v=us[i];
    if(v==null){b.textContent='—';el.className='uscell';continue;}
    b.textContent=v.range.toFixed(2)+'m';
    el.className='uscell'+(v.range<0.35?' danger':(v.range<0.8?' warn':''));
  }
}

async function blindTick(){
  if(blindBusy)return;
  blindBusy=true;
  try{
    const r=await probeGet('/scan.json?sectors=96');   // 96 格 ≈ 3.75°一个，够细
    blindData=r; blindAt=Date.now();
    blindUpdate(); drawBlind();
  }catch(e){
    const bar=document.getElementById('blindbar');
    if(bar&&Date.now()-blindAt>1500){bar.className='danger';bar.innerHTML='四周：<b>探针不可达</b>';}
  }finally{blindBusy=false;}
}

function blindStart(){
  if(blindTimer)return;
  blindTick();
  blindTimer=setInterval(blindTick,300);   // 3.3Hz：雷达本身 8.5Hz，但盲区环是给人看的，3Hz 已经连续；原来 150ms(6.7Hz) 让 ros_probe 多跑一倍 /scan.json 压缩
}

function camStop(){
  if(camAbort){try{camAbort.abort();}catch(e){} camAbort=null;}
  if(camRetry){clearTimeout(camRetry);camRetry=null;}
}
async function camRun(){
  const u=(document.getElementById('camurl').value||CAM_PRESETS[camKey]).trim();
  camStop();
  const ac=new AbortController(); camAbort=ac;
  camLastFrame=Date.now();
  camStatus('连接中…');
  try{
    const res=await fetch(u+(u.indexOf('?')<0?'?':'&')+'_='+Date.now(),
                          {signal:ac.signal,cache:'no-store'});
    if(!res.ok||!res.body)throw new Error('HTTP '+res.status);
    camStatus('已连接');
    const reader=res.body.getReader();
    let buf=new Uint8Array(0);
    for(;;){
      const r=await reader.read();
      if(r.done)break;
      const v=r.value;
      const nb=new Uint8Array(buf.length+v.length);
      nb.set(buf,0); nb.set(v,buf.length); buf=nb;
      const eoi=camFindLast(buf,[0xFF,0xD9]);
      if(eoi<0){
        if(buf.length>4*1024*1024)buf=new Uint8Array(0);   // 防止半截帧把缓冲撑爆
        continue;
      }
      const soi=camFindLast(buf,[0xFF,0xD8,0xFF],eoi);
      if(soi>=0)camDraw(buf.slice(soi,eoi+2));
      buf=(eoi+2<buf.length)?buf.slice(eoi+2):new Uint8Array(0);
    }
  }catch(e){
    if(e&&e.name==='AbortError')return;
    camStatus('断开：'+((e&&e.message)||e));
  }
  if(camAbort===ac){
    camAbort=null;
    camStatus('重连中…');
    camRetry=setTimeout(camRun,800);
  }
}
function setCam(k){
  camKey=k||camKey;
  document.getElementById('camurl').value=CAM_PRESETS[camKey];
  ['low','mid','high'].forEach(x=>{const b=document.getElementById('q_'+x);
    if(b)b.style.borderColor=x===camKey?'var(--accent)':'#2d3446';});
  camRun();
}
// "重连"：用输入框里的当前 URL（可手改分辨率/画质），不回到预设
function camReconnect(){ camRun(); }
// 看门狗：4 秒收不到新帧就重连（服务重启、切网络后能自愈）
setInterval(()=>{
  if(camAbort&&Date.now()-camLastFrame>4000){camStatus('无新帧，重连…');camRun();}
},2000);
setCam('mid');
blindStart();

// ---- 任务模式按钮：点击切换，当前模式高亮 ----
// follow 用 follow.start（会打开视觉白名单），其余直接 mode.set。
const MODE_LABEL={idle:'空闲',follow:'跟随',waypoint:'目标点',teleop:'人工接管',estop:'软急停'};
function paintModes(mode){
  document.querySelectorAll('#modes button').forEach(b=>
    b.classList.toggle('active', b.dataset.mode===mode));
  document.getElementById('mode').textContent='模式 '+(MODE_LABEL[mode]||mode||'—');
}
document.querySelectorAll('#modes button').forEach(btn=>{
  btn.addEventListener('click',()=>{
    const m=btn.dataset.mode;
    if(hardwareEstop&&m!=='estop'){
      document.getElementById('err').textContent='底盘硬件急停仍锁存，请先检查急停按钮和安全状态';return;
    }
    if(m==='follow'&&!(moduleState.use_camera&&moduleState.use_vision&&moduleState.use_lidar)){
      document.getElementById('err').textContent='跟随需要相机、视觉、雷达开启（导航由跟随模式自动处理）';return;
    }
    if(m==='follow') cmd('follow.start');
    else cmd('mode.set',{mode:m});
    paintModes(m);   // 先本地高亮，下一次 poll 用真实模式校正
  });
});
let last='';
// 麦克风电平条。dBFS 映射到 0~100%：-60dB(基本无声) 到 -6dB(很响)。
// 说话时条子要明显动起来；如果喊了它也不动，说明麦克风根本没收到，
// 这时调 gain / vad 都是白费，得先查硬件。
function paintMic(v){
  const fill=document.getElementById('micfill');
  const peakEl=document.getElementById('micpeak');
  const rmsEl=document.getElementById('micrms');
  const info=document.getElementById('micinfo');
  if(!fill)return;
  if(!v){
    rmsEl.textContent='—';
    info.textContent='语音节点未上报';
    fill.style.width='0%'; fill.className='fill';
    peakEl.style.left='0%';
    return;
  }
  const db = (v.dbfs!=null) ? v.dbfs : -120;
  // -60dB..-6dB -> 0..100%
  const pct = Math.max(0, Math.min(100, (db + 60) / 54 * 100));
  const pkDb = 20*Math.log10(Math.max(v.peak||0, 1e-6));
  const pkPct = Math.max(0, Math.min(100, (pkDb + 60) / 54 * 100));
  fill.style.width = pct.toFixed(1)+'%';
  fill.className = 'fill' + (db > -12 ? ' hot' : (db > -30 ? ' mid' : ''));
  peakEl.style.left = Math.min(99.5, pkPct).toFixed(1)+'%';
  rmsEl.textContent = db.toFixed(0)+' dB';
  const ok = db > -45;
  info.textContent = (ok ? '有声音' : '太安静') +
    ' · 增益'+ (v.gain!=null?v.gain.toFixed(1):'?') +
    ' · VAD ' + (v.vad!=null?v.vad.toFixed(2):'?');
}

async function poll(){
  try{
    const r=await fetch('/api/state'); const s=await r.json();
    // 位姿由面板侧代取并塞进 /api/state（不再每 500ms 直连 /probe/pose，
    // 那样探针一抖动页面就刷一屏 502）
    const pj=s.pose||null;
    const poseMap=pj&&pj.pose||null, poseOdom=pj&&pj.odom||null;
    // 车标跟随：位姿来自 /api/state（500ms），地图是静态图层，
    // 两者分离后车能动而地图不用重下。meta 里也带 robot，一起刷新。
    if(poseMap){
      const key=poseMap.x+','+poseMap.y+','+poseMap.yaw_deg;
      if(key!==lastRobotKey){
        lastRobotKey=key;
        refreshMapMeta(400).then(drawMapRobot);
      }
    }
    const dot=document.getElementById('dot');
    dot.className=s.connected?'ok':'bad';
    document.getElementById('conn').textContent=s.connected?'已连接':'未连接';
    const t=s.telemetry||{};
    // 顶栏常驻状态条要用最新的 telemetry（遥控时随时瞄一眼）。
    // 存在模块级变量里，健康看板 3s 刷新时也能拿来一起更新，
    // 避免两处轮询各持一份数据导致顶栏数字来回跳。
    STATE_TELE=t;
    // 位姿速览要 map 系坐标，而 telemetry 里只有 odom 系。
    // 面板已经从 /api/state 的 pose 字段拿到两者，直接挂到 t 上带给
    // updateTopStrip -> updatePoseBar，不必让它们再各自去查。
    t._poseMap=poseMap;
    t._poseOdom=poseOdom;
    paintMic(t.voice_level);
    const chassis=t.chassis||{};
    hardwareEstop=!!t.estop||String(chassis.state||'').toUpperCase()==='ESTOP'||
      String(chassis.flags||'').split(',').some(x=>x.trim().toUpperCase()==='ESTOP');
    // 顶栏 500ms 更新一次（它只依赖 telemetry，不需要等健康看板）
    updateTopStrip(t,null);
    paintModes(t.mode||'');
    // 电压/电量：优先 chassis（已修好只认 chassis 段），再退 power，再退探针 battery。
    const pw=t.power||{};
    const battV=pw.batt_v, battP=pw.batt_pct;
    // CPU：优先用 remote_bridge 采的 /proc/stat 真实占用率。load1 是"可运行
    // 任务数"，40 个节点 900+ 线程下恒大于核数，除以核数会算出 150%+ 的假过载，
    // 只在没有 busy_pct 时降级显示，并明确标注它是 loadavg。
    const busy=t.cpu&&t.cpu.busy_pct, load=t.cpu&&t.cpu.load1, cores=t.cpu&&t.cpu.cores;
    let loadTxt='—';
    if(busy!=null){loadTxt=busy.toFixed(1)+' %';
      if(load!=null)loadTxt+=` (load ${load.toFixed(1)}/${cores||'?'})`;}
    else if(load!=null){loadTxt=`load ${load.toFixed(1)}`+(cores?` / ${cores}核`:'');}
    const memPct=t.mem&&t.mem.used_pct;
    document.getElementById('tele').innerHTML=Object.entries({
      模式:MODE_LABEL[t.mode]||t.mode, 急停:hardwareEstop?'硬件锁存':'解除',
      人工接管:t.teleop?'是':'否', MQTT:t.mqtt_connected?'在线':'离线',
      '电压(底盘)':battV!=null?(battV+' V'):'—',
      电压原始值:pw.batt_mv!=null?(pw.batt_mv+' mV'):'—',
      '电量(固件)':battP!=null?(battP+' %'):'未知',
      // 地图上画的是 map 系，这里必须显示 map 系，否则数字和标记对不上。
      // 两行都取自探针 /pose，保证同一个 odom 基准（EKF 融合），
      // 关系是：位置(map) = map->odom ⊗ 位置(odom)。
      '位置(map)':poseMap?`X ${poseMap.x} Y ${poseMap.y} 朝${poseMap.yaw_deg}°${poseMap.source==='odom'?' (近似)':''}`:'—',
      '位置(odom基准)':poseOdom?`X ${poseOdom.x} Y ${poseOdom.y} 朝${poseOdom.yaw_deg}°`:'—',
      速度:t.pose?`${t.pose.vx||0} m/s ${t.pose.wz||0} rad/s`:'—',
      雷达:t.sensors?`${t.sensors.scan_hz}Hz 最近${t.sensors.scan_min_m}m ${t.sensors.scan_points}点`:'—',
      网络:t.net?`${t.net.iface} ${t.net.ip}`:'—',
      'CPU负载':loadTxt, 温度:t.cpu&&t.cpu.temp_c!=null?(t.cpu.temp_c+' ℃'):'—',
      内存:memPct!=null?(memPct+' %'):'—',
      磁盘:t.disk_used_pct!=null?(t.disk_used_pct+' %'):'—'
    }).map(([k,v])=>`<b>${k}</b><span>${v==null?'—':v}</span>`).join('');
    document.getElementById('err').textContent=s.last_error||'';
    const log=[...(s.events||[]).map(e=>'event '+JSON.stringify(e)),...(s.acks||[]).map(a=>'ack '+JSON.stringify(a))].join('\\n');
    if(log!==last){last=log;document.getElementById('log').textContent=log;}
    showVoice(s.events||[]);
    // ACK 是最近 20 条的缓存，只处理最新且尚未见过的那条，避免旧错误
    // 每 500ms 都重置接管状态并触发重复 enable。
    const newestAck=(s.acks||[])[0];
    if(newestAck&&newestAck.msg_id!==lastAckSeen){
      lastAckSeen=newestAck.msg_id;
      if(newestAck.code==='NEED_ENABLE')teleopOn=false;
    }
    // 车端主动结束接管（看门狗超时、或别处发了 teleop.disable）时立刻清状态。
    // 只靠 NEED_ENABLE 要等下一帧被拒才发现，中间会有最长 500ms 的"假接管中"。
    const newestEvt=(s.events||[])[0];
    if(newestEvt&&newestEvt.ts!==lastEvtSeen){
      lastEvtSeen=newestEvt.ts;
      if(newestEvt.kind==='teleop_stopped'){teleopOn=false;stopTimer(false);}
    }
  }catch(e){document.getElementById('conn').textContent='面板断开';}
}

// ---- 建图 / 地图 / 系统：经 /probe/* 反代到车上 ros_probe（127.0.0.1:8095）----
let sysCache=null;
async function probeGet(p){const r=await fetch('/probe'+p);return r.json();}
async function probePost(p,b){const r=await fetch('/probe'+p,{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify(b||{})});return r.json();}
function perr(j){document.getElementById('err').textContent=(j&&j.message)||'操作失败';}

// ---- 分组折叠 ----
// 默认只展开「驾驶控制」和「视野」（遥控/建图最常用），
// 其余收起，整页从 4700px 压到约 1200px，找东西不用滚 8 屏。
// 展开状态存 localStorage（键 cerb.groups），下次打开保持上次的样子。
function toggleGroup(hd){
  const g=hd.parentElement;
  if(!g||!g.classList.contains('collapsible'))return;
  g.classList.toggle('collapsed');
  saveGroups();
}
function saveGroups(){
  const st={};
  document.querySelectorAll('.group.collapsible').forEach(g=>{
    st[g.dataset.g]=!g.classList.contains('collapsed');
  });
  try{localStorage.setItem('cerb.groups',JSON.stringify(st));}catch(e){}
}
function initGroups(){
  let st={};
  try{st=JSON.parse(localStorage.getItem('cerb.groups')||'{}')||{};}catch(e){}
  document.querySelectorAll('.group.collapsible').forEach(g=>{
    // 没存过就用 HTML 上的 data-open 默认值
    const open=(g.dataset.g in st)?st[g.dataset.g]:(g.dataset.open==='1');
    g.classList.toggle('collapsed',!open);
  });
}
// 折叠后在标题右侧显示「N 项」或故障数，否则收起来就看不见问题。
// 由健康看板的数据驱动（每 3s 刷新时调用）。
function updateGroupSums(health){
  const bad={};
  const cnt={};
  const map={drive:['任务模式','人工控制','安全'],view:['视频'],
             map:['建图与地图'],
             tele:['语音助手','状态'],load:['功能健康','模块开关','各模式刚需参考'],
             sys:['系统总览','回执 / 事件']};
  // 把健康数据里的故障算到「整机与负载」组（功能健康卡在那组）
  if(health&&health.counts){
    const c=health.counts;
    const n=(c.down||0)+(c.stale||0);
    if(n>0)bad.load=(c.down>0?'bad':'warn');
    cnt.load=n;
  }
  document.querySelectorAll('.group.collapsible').forEach(g=>{
    const el=g.querySelector(':scope > .grouphd > .gsum');
    if(!el)return;
    const k=g.dataset.g;
    const n=cnt[k]||0;
    const title=(map[k]||[]).length;
    if(n>0){
      el.hidden=false;
      el.className='gsum '+(bad[k]||'');
      el.textContent=(bad[k]==='bad'?'✕ ':'! ')+n+' 项异常';
    }else{
      el.hidden=true;
    }
  });
}

// ---- 顶栏常驻状态条 ----
// 遥控时最需要随时瞄一眼的几个数字，从第 3 屏的「状态」卡片提上来。
function setTs(id,txt,cls){
  const el=document.getElementById(id);
  if(!el)return;
  const b=el.querySelector('b');
  if(b)b.textContent=txt;
  el.className='ts'+(cls?(' '+cls):'');
}
function updateTopStrip(t,health){
  if(!t)return;
  setTs('ts-mode',MODE_LABEL[t.mode]||t.mode||'—',
    (t.mode==='estop')?'bad':(t.mode==='idle'?'':'ok'));
  const es=hardwareEstop||String(t.estop).toLowerCase()==='true';
  setTs('ts-estop',es?'锁存':'解除',es?'bad':'ok');
  const pw=t.power||{};
  setTs('ts-batt',pw.batt_v!=null?(pw.batt_v.toFixed(2)+'V'):'—',
    (pw.batt_v!=null&&pw.batt_v<7.2)?'bad':'');
  const v=t.velocity||{};
  setTs('ts-vel',(v.vx!=null?v.vx.toFixed(2):'0')+' / '+
    (v.wz!=null?v.wz.toFixed(2):'0'),'');
  const sen=t.sensors||{};
  const shz=t.scan_hz!=null?t.scan_hz:sen.scan_hz;
  const sage=t.scan_age_s!=null?t.scan_age_s:sen.scan_age_s;
  // 雷达看「多久没更新」而不是只看频率：驱动死了 hz 会停在旧值
  let scanCls='',scanTxt='—';
  if(shz!=null){scanTxt=shz.toFixed(1)+'Hz';scanCls='ok';}
  if(sage!=null&&Number(sage)>5){scanTxt='离线 '+(+sage).toFixed(0)+'s';scanCls='bad';}
  setTs('ts-scan',scanTxt,scanCls);
  if(health&&health.counts){
    const c=health.counts;
    const n=(c.down||0)+(c.stale||0);
    setTs('ts-health',n>0?(n+' 项异常'):'全部正常',n>0?'bad':'ok');
  }
  const busy=t.cpu&&t.cpu.busy_pct;
  const load=t.cpu&&t.cpu.load1;
  setTs('ts-cpu',busy!=null?(busy.toFixed(0)+'%'):(load!=null?('load '+load.toFixed(1)):'—'),
    (busy!=null&&busy>82)?'warn':'');
  setTs('ts-temp',(t.cpu&&t.cpu.temp_c!=null)?(t.cpu.temp_c+'℃'):'—',
    (t.cpu&&t.cpu.temp_c>75)?'warn':'');
  updateSafeStrip(t);
  updatePoseBar(t);
}

// ---- 安全卡右侧状态 ----
// 三个「现在到底能不能动」的关键判据，从日志里提出来贴到急停按钮旁边：
//   底盘：串口链路 + 使能位（LINK_OK / MOTION_EN）
//   雷达看门狗：/scan 是否新鲜（失流会锁存急停，必须能看见）
//   速度源：当前模式的 cmd_vel 是否在更新（断线会被仲裁器判定停车）
function updateSafeStrip(t){
  if(!t)return;
  const set=(id,txt,cls)=>{
    const el=document.getElementById(id);
    if(!el)return;
    el.className='sk'+(cls?' '+cls:'');
    const b=el.querySelector('b');
    if(b)b.textContent=txt;
  };
  // 底盘
  const ch=t.chassis||{};
  const f=String(ch.flags||'');
  if(ch.state==='RUN'||f.includes('MOTION_EN')){
    set('sk-chassis','就绪','ok');
  }else if(ch.state==='ESTOP'||f.includes('ESTOP')){
    set('sk-chassis','急停锁存','bad');
  }else if(ch.link_alive===false||f.includes('LINK_LOST')){
    set('sk-chassis','链路断开','bad');
  }else if(ch.state){
    set('sk-chassis',ch.state,'warn');
  }else{
    set('sk-chassis','—','');
  }
  // 雷达看门狗
  const sen=t.sensors||{};
  const sage=t.scan_age_s!=null?t.scan_age_s:sen.scan_age_s;
  if(sage==null){set('sk-lidar','无数据','warn');}
  else if(Number(sage)>5){set('sk-lidar','失流 '+(+sage).toFixed(0)+'s','bad');}
  else{set('sk-lidar','正常','ok');}
  // 速度源
  const v=t.velocity||{};
  const mode=t.mode||'';
  if(mode==='idle'||mode==='estop'){
    set('sk-cmd','不适用','');
  }else if(v.vx!=null&&Math.abs(v.vx)>0.001){
    set('sk-cmd','有输出','ok');
  }else if(mode){
    set('sk-cmd','待命','warn');
  }else{set('sk-cmd','—','');}
}

// ---- 视频卡下方的位姿速览 ----
function updatePoseBar(t){
  if(!t)return;
  const g=id=>document.getElementById(id);
  const setTxt=(id,txt,dim)=>{
    const el=g(id);
    if(!el)return;
    el.textContent=txt;
    el.className=dim?'dimv':'';
  };
  // 位姿优先用 map 系（updateTopStrip 的调用方已把 pj 塞进 t._pose）
  const pm=t._poseMap||null, po=t._poseOdom||null;
  const p=pm||po;
  if(p&&p.x!=null){
    setTxt('pb-xy',p.x.toFixed(2)+', '+p.y.toFixed(2),false);
    setTxt('pb-yaw',(p.yaw_deg!=null?p.yaw_deg.toFixed(0)+'°':'—'),false);
  }else{
    setTxt('pb-xy','无定位',true);
    setTxt('pb-yaw','—',true);
  }
  const v=t.velocity||{};
  if(v.vx!=null){
    setTxt('pb-vel',
      Math.abs(v.vx).toFixed(2)+' m/s · '+
      (v.wz!=null?Math.abs(v.wz).toFixed(2):'0')+' rad/s',
      Math.abs(v.vx)<0.005&&Math.abs(v.wz||0)<0.005);
  }else{
    setTxt('pb-vel','—',true);
  }
  setTxt('pb-goal',t.active_goal?String(t.active_goal):'无',!t.active_goal);
}

// ---- 功能健康看板 ----
// 数据来自 /probe/health（探针 8095），每 3 秒拉一次。
// 为什么不塞进 /api/state 的 500ms 轮询：健康状态变化很慢（秒级），
// 500ms 一趟纯属浪费，而且探针抖动时会把整个状态拖挂。
const HSTATE={ok:'正常',stale:'已停止',down:'未启动',idle:'未启用'};
const HCOLOR={ok:'var(--ok)',stale:'var(--warn)',down:'var(--bad)',idle:'#3d4657'};
let healthTimer=null;
async function refreshHealth(){
  try{
    const j=await probeGet('/health');
    const badge=document.getElementById('hbadge');
    const hint=document.getElementById('hhint');
    if(!j.ok){
      badge.className='hbadge down';badge.textContent='探针异常';
      hint.textContent=(j&&j.message)||'';
      return;
    }
    const c=j.counts||{};
    badge.className='hbadge '+(j.overall||'down');
    badge.textContent=HSTATE[j.overall]||j.overall||'未知';
    // 只把「需要人处理」的说清楚，正常的不啰嗦
    const bad=[];
    if(c.down>0)bad.push(c.down+' 项未启动');
    if(c.stale>0)bad.push(c.stale+' 项已停止');
    hint.textContent=bad.length?bad.join(' · ')
      :(j.stack_active?'各功能均在出数据':'整机栈未运行，功能全部待命');
    const box=document.getElementById('health');
    const list=(j.modules||[]).map(m=>{
      const st=m.state||'idle';
      const ageTxt=(m.age!=null)?(m.age<1?'刚刚':m.age.toFixed(1)+'s 前'):'';
      // 有值（跟随状态/语音状态）时优先显示值，它比 age 有用得多
      const valTxt=m.value?(' · '+m.value):'';
      const det=m.detail||HSTATE[st]||'';
      // 语音是可独立启停的模块，直接在卡片里给按钮，
      // 免得为了开语音去重启整机（那是 40~60s）。
      const act=(m.key==='voice')
        ? (m.node_present
            ? '<button class="hbtn" onclick="voiceCtl(0)">关闭语音</button>'
            : '<button class="hbtn go" onclick="voiceCtl(1)">开启语音</button>')
        : '';
      return `<div class="hitem ${st}" title="${(det||'')}">`
        +`<div class="hhd"><span class="hdot"></span>${m.name||m.key}`
        +`<span style="flex:1"></span><span style="font-size:10px;color:var(--dim)">`
        +`${HSTATE[st]||st}</span></div>`
        +`<div class="hdet">${det}${valTxt}</div>`
        +`<div class="hdet" style="opacity:.65">${ageTxt}</div>${act}</div>`;
    }).join('');
    box.innerHTML=list||'<div class="hdet">暂无数据</div>';
    // 顺手更新折叠标题上的「N 项异常」和顶栏的功能状态，
    // 否则收起分组后完全看不见故障。
    updateGroupSums(j);
    updateTopStrip(STATE_TELE, j);
  }catch(e){
    const badge=document.getElementById('hbadge');
    if(badge){badge.className='hbadge down';badge.textContent='探针未连接';}
  }
}

// 语音开关。on=1 启动，on=0 停止。
// 启动接口会阻塞约 4s（等节点确认没秒退），所以按钮先置忙再恢复，
// 否则用户会以为没点到而连点好几次。
async function voiceCtl(on){
  const btns=document.querySelectorAll('.hbtn');
  btns.forEach(b=>{b.disabled=true;b.textContent=on?'启动中…':'停止中…';});
  try{
    const j=await probePost(on?'/voice/start':'/voice/stop',{});
    if(!j.ok)perr(j);
    else document.getElementById('err').textContent=j.message||'';
  }catch(e){
    document.getElementById('err').textContent='语音操作失败：'+e;
  }
  await refreshHealth();
}
function startHealth(){
  if(healthTimer)return;
  refreshHealth();
  healthTimer=setInterval(refreshHealth,3000);
}

function tsStr(s){if(!s)return '—';const d=new Date(s*1000);return d.toLocaleString('zh-CN',{month:'2-digit',day:'2-digit',hour:'2-digit',minute:'2-digit'});}
async function mapStart(){
  const explore=document.getElementById('mapExplore').checked;
  const backend=document.getElementById('mapBackend').value;
  if(explore&&backend!=='slam_toolbox'){
    document.getElementById('err').textContent='自主探索只支持 slam_toolbox（cartographer_ros 未安装）';
    return;
  }
  if(explore&&!confirm('自主探索会自己开动车辆（Nav2 规划、任务层 waypoint）。请确认场地无障碍、急停在手，继续？'))return;
  // 自主探索时任务层必须是 waypoint：那是 Nav2 速度进仲裁器的唯一入口。
  const j=await probePost('/mapping/start',{
    backend:backend,
    use_task:explore||document.getElementById('mapTask').checked,
    task_mode:explore?'waypoint':'teleop',
    explore:explore,
    restore_stack:document.getElementById('mapRestore').checked});
  if(!j.ok)perr(j);document.getElementById('mapstat').textContent=j.message;refreshMap();
}
async function mapStop(){const j=await probePost('/mapping/stop',{restore_stack:document.getElementById('mapRestore').checked});if(!j.ok)perr(j);document.getElementById('mapstat').textContent=j.message;refreshMap();}
async function loadModules(force){
  try{
    const s=await probeGet('/modules');
    moduleState=s.modules||moduleState;
    if(force||!window._modulesLoaded){
      document.getElementById('mod_camera').checked=!!moduleState.use_camera;
      document.getElementById('mod_lidar').checked=!!moduleState.use_lidar;
      document.getElementById('mod_vision').checked=!!moduleState.use_vision;
      document.getElementById('mod_navigation').checked=!!moduleState.use_navigation;
      document.getElementById('bootMode').value=moduleState.task_mode||'idle';
      document.getElementById('followMode').value=(moduleState.follow_force_nav2===false)?'local':'global';
      window._modulesLoaded=true;
    }
    document.getElementById('stackstat').innerHTML=`<b>整机栈</b><span>${s.stack_active?'运行中':'已停止'}</span><b>建图</b><span>${s.mapping_running?'运行中':'未运行'}</span>`;
    const blocked=!!s.mapping_running;
    document.getElementById('applyModules').disabled=blocked;
    document.querySelectorAll('#stackstat').forEach(x=>x.dataset.mapping=blocked?'1':'0');
  }catch(e){document.getElementById('stackstat').innerHTML='<b>控制探针</b><span>未连接</span>';}
}
async function applyModules(){
  if(!confirm('应用模块设置将重启整机栈。请先确保机器人已停稳。继续？'))return;
  const modules={
    use_camera:document.getElementById('mod_camera').checked,
    use_lidar:document.getElementById('mod_lidar').checked,
    use_vision:document.getElementById('mod_vision').checked,
    use_navigation:document.getElementById('mod_navigation').checked,
    task_mode:document.getElementById('bootMode').value,
    follow_force_nav2:document.getElementById('followMode').value!=='local'
  };
  const j=await probePost('/modules',{modules});
  if(!j.ok)perr(j);else document.getElementById('err').textContent=j.message;
  await loadModules(true);refreshMap();
}
async function lowLoadTeleop(){
  document.getElementById('mod_camera').checked=true;
  document.getElementById('mod_lidar').checked=true;
  document.getElementById('mod_vision').checked=false;
  document.getElementById('mod_navigation').checked=false;
  document.getElementById('bootMode').value='idle';
  await applyModules();
}
async function startStack(){
  if(!confirm('启动整机栈？车辆将按当前上电模式启动。'))return;
  const j=await probePost('/stack/start',{});
  if(!j.ok)perr(j);else document.getElementById('err').textContent=j.message;
  await loadModules(true);
}
async function stopStack(){
  if(!confirm('先触发急停，再停止整机栈。停止后网页遥控不可用，继续？'))return;
  const r=await fetch('/api/command',{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify({command_type:'safety.estop',payload:{}})});
  const ack=await r.json().catch(()=>({ok:false,message:'急停命令发送失败'}));
  if(!ack.ok){perr(ack);return;}
  await new Promise(resolve=>setTimeout(resolve,600));
  const j=await probePost('/stack/stop',{});
  if(!j.ok)perr(j);else document.getElementById('err').textContent=j.message;
  await loadModules(true);
}
async function saveMap(){
  let n=document.getElementById('saveName').value.trim();
  if(!n){const d=new Date();n='room_'+String(d.getMonth()+1).padStart(2,'0')+String(d.getDate()).padStart(2,'0')+'_'+String(d.getHours()).padStart(2,'0')+String(d.getMinutes()).padStart(2,'0');document.getElementById('saveName').value=n;}
  const j=await probePost('/map/save',{name:n});if(!j.ok)perr(j);document.getElementById('mapstat').textContent=j.message;
}
async function delMap(n){if(!confirm('删除地图 '+n+' 的全部文件？'))return;const j=await probePost('/map/delete',{name:n});if(!j.ok)perr(j);refreshMap();}
// 实测（C++ 探针，358x237 地图）：scale=1 渲染+PNG 编码 12ms / 3.8KB，
// scale=2 是 35ms / 7KB。早期 Python 版这里是 26% CPU，那个数字已经作废，
// 不要照着它做节流。下面三条保留，但理由换成省流量和耗电：
//   1) 卡片用 scale=1，浏览器自己拉伸，反正卡片就巴掌大；
//   2) 只有「建图运行中」才定时刷新——没在建图时地图不会变，刷了纯耗电；
//   3) 刷新周期 6s（走 4G 时每张 3.8KB，比视频流便宜得多）。
let mapImgKey=null;
function loadMapImg(force,mappingRunning){
  const key=mappingRunning?Date.now():'static';
  if(!force && key===mapImgKey)return;
  mapImgKey=key;
  // robot=0：车标由 #maprobot 图层单独画，随位姿高频跟随。
  // 原来车标烤在 PNG 里，定位模式下这张图是静态的（key='static'），
  // 车开到哪车标都不动，和"位置更新不及时"的现象完全一致。
  const el=document.getElementById('mapcv');
  // 图是异步加载的：位姿先到、图后到时 drawMapRobot 会因为 naturalWidth=0
  // 直接返回，而位姿不变就不会再重画。所以必须挂 onload 补一次。
  el.onload=()=>drawMapRobot();
  el.src='/probe/map.png?scale=1&robot=0&t='+Date.now();
  bindMapCard();
}

// 把 map 系位姿画到地图卡上。用 imgDrawnRect 还原 object-fit:contain 的
// 实际绘制区域，否则 aspect-ratio 留下的空白会让车标整体偏移。
// ==================== 命名点位（POI）====================
// 在地图上点一个位置起名（如"柜台"），之后可以语音「去柜台」导航过去。
// 数据存在探针侧 maps/pois.json，跟随地图名分组。
let poiPoints=[];          // 当前地图的点位
let poiSelected=null;      // 当前选中的点位（高亮显示）
let poiMapName='';         // 点位所属地图名（防止切图后写过期的图）
let poiBusy=false;

async function poiReload(force){
  if(poiBusy)return;
  poiBusy=true;
  try{
    const mapName=(mapMeta&&mapMeta.map_name)||'';
    const j=await probeGet('/poi.json'+(mapName?('?map='+encodeURIComponent(mapName)):''));
    if(j&&j.ok){
      poiPoints=j.points||[];
      poiMapName=j.map||'';
      if(poiSelected&&!poiPoints.some(x=>x.name===poiSelected.name))poiSelected=null;
      poiRenderList();
      drawMapPoiOn('mappoi','mapcv');
      drawMapPoiOn('mapbigpoi','mapbigimg');
    }
  }catch(e){/* 探针没起时静默，别刷屏 */}
  poiBusy=false;
}

function poiRenderList(){
  const el=document.getElementById('poilist');
  if(!el)return;
  if(!poiPoints.length){
    el.innerHTML='<div class="poiempty">还没有点位。在图上点一下位置，再点「＋ 加点位」。</div>';
    return;
  }
  el.innerHTML=poiPoints.map((p,i)=>{
    const sel=(poiSelected&&poiSelected.name===p.name);
    const al=(p.aliases&&p.aliases.length)
      ? '<span class="poial">'+p.aliases.map(esc).join(' / ')+'</span>' : '';
    return '<div class="poirow'+(sel?' sel':'')+'" data-i="'+i+'">'
      +'<span class="poidot'+(sel?' sel':'')+'"></span>'
      +'<span class="poinm" data-i="'+i+'" title="点击填入导航目标">'+esc(p.name)+al
      +'<span class="poicd">'+p.x.toFixed(2)+', '+p.y.toFixed(2)+'</span></span>'
      +'<span class="poiact">'
      +'<button data-act="nav" data-i="'+i+'" title="填入导航目标">导航</button>'
      +'<button data-act="edit" data-i="'+i+'" title="改名或改别名">编辑</button>'
      +'<button class="del" data-act="del" data-i="'+i+'" title="删除这个点位">删</button>'
      +'</span></div>';
  }).join('');

  // 用事件委托：避免把点位名拼进 onclick 字符串（名字里有引号就会炸）
  if(!el._poiBound){
    el._poiBound=true;
    el.addEventListener('click',ev=>{
      const btn=ev.target.closest('[data-act]');
      const i=btn?parseInt(btn.dataset.i,10):parseInt(ev.target.closest('[data-i]')?.dataset.i,10);
      if(!isFinite(i)||!poiPoints[i])return;
      const act=btn?btn.dataset.act:'nav';
      if(act==='nav')poiGoto(i);
      else if(act==='edit')poiStartEdit(poiPoints[i]);
      else if(act==='del')poiDelete(poiPoints[i].name);
    });
  }
}

// 把点位画到指定 canvas 上（与车标同一套坐标映射）
function drawMapPoiOn(cvId, imgId){
  const cv=document.getElementById(cvId), img=document.getElementById(imgId);
  if(!cv||!img)return;
  const box=img.getBoundingClientRect();
  const W=Math.round(box.width), H=Math.round(box.height);
  if(W<=0||H<=0)return;
  if(cv.width!==W||cv.height!==H){cv.width=W;cv.height=H;}
  const g=cv.getContext('2d');
  g.clearRect(0,0,W,H);
  const m=mapMeta;
  if(!m||!m.has_map||!img.naturalWidth||!poiPoints.length)return;
  const d=imgDrawnRect(img);
  const relX=d.left-box.left, relY=d.top-box.top;
  const fs=Math.max(10,Math.min(13,Math.min(W,H)*0.042));
  const r=Math.max(6,Math.min(10,Math.min(W,H)*0.020));   // 标记半径跟着缩放
  g.font=fs+'px ui-monospace,monospace';
  g.textBaseline='middle';

  for(const p of poiPoints){
    const fx=(p.x-m.origin_x)/m.resolution/m.width;
    const fy=1-(p.y-m.origin_y)/m.resolution/(m.height-1||1);
    const x=relX+fx*d.width, y=relY+fy*d.height;
    if(!isFinite(x)||!isFinite(y))continue;

    const sel=(poiSelected&&poiSelected.name===p.name);
    const main=sel?'#ffc83c':'#8fa4c8';       // 选中黄，普通是柔和蓝灰（不刺眼）

    // ---- 标记本体：水滴形图钉（尖朝下，落点就是坐标点）----
    // 用图钉而不是圆，是为了让"锚点"一眼可见，也不会被误认成范围圈。
    const tipY=y, headY=y-r*2.1, headR=r;
    g.beginPath();
    g.arc(x, headY, headR, Math.PI*0.82, Math.PI*0.18, false);   // 上部圆头
    g.lineTo(x, tipY);                                          // 收成尖
    g.closePath();
    // 描边 + 填充
    g.fillStyle=sel?'rgba(255,200,60,0.96)':'rgba(143,164,200,0.94)';
    g.fill();
    g.lineWidth=Math.max(1.2,r*0.26);
    g.strokeStyle='rgba(10,14,22,0.95)';
    g.stroke();
    // 圆头中心一个深色小点，看起来像图钉的孔
    g.beginPath();
    g.arc(x, headY, headR*0.34, 0, Math.PI*2);
    g.fillStyle='rgba(10,14,22,0.85)';
    g.fill();

    // ---- 落点十字（很小的准心，标出真正的坐标位置）----
    g.beginPath();
    g.moveTo(x-r*0.55, tipY); g.lineTo(x+r*0.55, tipY);
    g.moveTo(x, tipY-r*0.55); g.lineTo(x, tipY+r*0.55);
    g.strokeStyle=sel?'rgba(255,200,60,0.9)':'rgba(143,164,200,0.8)';
    g.lineWidth=Math.max(1,r*0.18);
    g.stroke();

    // ---- 名称：贴在图钉上方，带底衬保证任何地图底色都能读 ----
    const label=p.name;
    const tw=g.measureText(label).width;
    const tx=x-tw/2, ty=headY-headR-fs*0.85;
    const padX=fs*0.36, padY=fs*0.24;
    g.beginPath();
    const bx=tx-padX, by=ty-fs*0.62-padY;
    const bw=tw+padX*2, bh=fs*1.24+padY*2;
    const rr=Math.min(4, fs*0.3);
    g.moveTo(bx+rr,by);
    g.arcTo(bx+bw,by,bx+bw,by+bh,rr);
    g.arcTo(bx+bw,by+bh,bx,by+bh,rr);
    g.arcTo(bx,by+bh,bx,by,rr);
    g.arcTo(bx,by,bx+bw,by,rr);
    g.closePath();
    g.fillStyle='rgba(10,14,22,0.78)';
    g.fill();
    if(sel){g.strokeStyle='rgba(255,200,60,0.75)';g.lineWidth=1;g.stroke();}
    g.fillStyle=sel?'#ffd97a':'#c8d4e8';
    g.fillText(label, tx, ty);
  }
}

function poiGoto(i){
  const p=poiPoints[i];
  if(!p)return;
  document.getElementById('gx').value=p.x.toFixed(2);
  document.getElementById('gy').value=p.y.toFixed(2);
  // 点位没存朝向时留空（= 按行进方向），不要硬填 0 —— 0 是「必须朝正东」，
  // 会逼车绕一圈再转回来。
  document.getElementById('gyaw').value=
    (p.yaw_deg!=null)?p.yaw_deg.toFixed(1):'';
  poiSelected=p;
  drawMapPoiOn('mappoi','mapcv');
  drawMapPoiOn('mapbigpoi','mapbigimg');
  document.getElementById('mapcardpos').textContent=
    '已选「'+p.name+'」 X '+p.x.toFixed(2)+' Y '+p.y.toFixed(2)+'（导航目标已填好，点「下发目标」）';
}

// 点地图上的点位标记时选中（在图钉半径内）
function poiHitTest(ev,img){
  if(!mapMeta||!mapMeta.has_map||!img.naturalWidth||!poiPoints.length)return null;
  const box=img.getBoundingClientRect();
  const d=imgDrawnRect(img);
  const m=mapMeta;
  const tol=Math.max(14, Math.min(box.width,box.height)*0.030);
  let best=null, bestD=1e9;
  for(const p of poiPoints){
    const fx=(p.x-m.origin_x)/m.resolution/m.width;
    const fy=1-(p.y-m.origin_y)/m.resolution/(m.height-1||1);
    const px=d.left+fx*d.width, py=d.top+fy*d.height;
    const dd=Math.hypot(ev.clientX-px, ev.clientY-py);
    if(dd<tol && dd<bestD){best=p;bestD=dd;}
  }
  return best;
}

// 新增/编辑点位：在图上点一下 -> 弹窗填名字
let poiPending=null;   // {x,y,yaw_deg}
function poiStartAdd(){
  const w=mapCardPick||window._mapPick;
  if(!w){alert('先在地图上点一下要放点位的位置');return;}
  poiPending={x:w.x,y:w.y,yaw_deg:(w.yaw_deg!=null?w.yaw_deg:0)};
  document.getElementById('poiDlgTitle').textContent='新增点位';
  document.getElementById('poiName').value='';
  document.getElementById('poiAlias').value='';
  document.getElementById('poiCoord').textContent=
    'X '+w.x.toFixed(2)+'  Y '+w.y.toFixed(2)+'  朝向 '+(w.yaw_deg!=null?w.yaw_deg.toFixed(0):0)+'°';
  document.getElementById('poiDlg').style.display='flex';
  setTimeout(()=>document.getElementById('poiName').focus(),50);
}

function poiStartEdit(p){
  poiPending={x:p.x,y:p.y,yaw_deg:p.yaw_deg||0,oldName:p.name};
  document.getElementById('poiDlgTitle').textContent='编辑「'+p.name+'」';
  document.getElementById('poiName').value=p.name;
  document.getElementById('poiAlias').value=(p.aliases||[]).join(' ');
  document.getElementById('poiCoord').textContent=
    'X '+p.x.toFixed(2)+'  Y '+p.y.toFixed(2)+'  朝向 '+(p.yaw_deg||0).toFixed(0)+'°';
  document.getElementById('poiDlg').style.display='flex';
  setTimeout(()=>document.getElementById('poiName').focus(),50);
}

function poiDlgClose(){document.getElementById('poiDlg').style.display='none';poiPending=null;}

async function poiDlgOk(){
  if(!poiPending)return;
  const nm=(document.getElementById('poiName').value||'').trim();
  if(!nm){alert('点位名称不能为空');return;}
  const al=(document.getElementById('poiAlias').value||'')
    .split(/[,，、;；\s]+/).map(x=>x.trim()).filter(Boolean);
  const mapName=poiMapName||(mapMeta&&mapMeta.map_name)||'';
  if(!mapName){alert('还没有地图，先建图或载入一张地图');return;}
  const j=await probePost('/poi/save',{map:mapName,name:nm,aliases:al,
    x:poiPending.x,y:poiPending.y,yaw_deg:poiPending.yaw_deg||0});
  document.getElementById('mapcardpos').textContent=j.message||'';
  if(!j.ok){perr(j);return;}
  poiDlgClose();
  await poiReload(true);
}

async function poiDelete(name){
  if(!confirm('删除点位「'+name+'」？'))return;
  const mapName=poiMapName||(mapMeta&&mapMeta.map_name)||'';
  const j=await probePost('/poi/delete',{map:mapName,name:name});
  document.getElementById('mapcardpos').textContent=j.message||'';
  if(!j.ok)perr(j);
  if(poiSelected&&poiSelected.name===name)poiSelected=null;
  await poiReload(true);
}

// 点位列表：每行 = 名称 + 三个动作（导航/编辑/删除）

// ======================================================

function drawMapRobotOn(cvId, imgId){
  const cv=document.getElementById(cvId), img=document.getElementById(imgId);
  if(!cv||!img)return;
  const box=img.getBoundingClientRect();
  const W=Math.round(box.width), H=Math.round(box.height);
  if(W<=0||H<=0)return;
  if(cv.width!==W||cv.height!==H){cv.width=W;cv.height=H;}
  const g=cv.getContext('2d');
  g.clearRect(0,0,W,H);
  const m=mapMeta;
  const rb=m&&m.robot;
  if(!m||!m.has_map||!rb||!img.naturalWidth)return;
  const d=imgDrawnRect(img);
  const relX=d.left-box.left, relY=d.top-box.top;
  // map 系 -> 图上归一化坐标（与 mapClientToWorld 互逆）
  const fx=(rb.x-m.origin_x)/m.resolution/m.width;
  const fy=1-(rb.y-m.origin_y)/m.resolution/(m.height-1||1);
  const x=relX+fx*d.width, y=relY+fy*d.height;
  if(!isFinite(x)||!isFinite(y))return;
  // 尺寸随卡片缩放：小卡片上也要看得见
  const r=Math.max(5,Math.min(W,H)*0.035);
  const yaw=(rb.yaw_deg||0)*Math.PI/180;
  g.save();
  g.translate(x,y);
  g.rotate(-yaw);            // canvas y 向下，ROS yaw 逆时针为正 => 取负
  // 朝向三角
  g.beginPath();
  g.moveTo(r*1.5,0);
  g.lineTo(-r*0.9,r*0.95);
  g.lineTo(-r*0.45,0);
  g.lineTo(-r*0.9,-r*0.95);
  g.closePath();
  g.fillStyle='rgba(56,189,248,0.92)';
  g.fill();
  g.lineWidth=Math.max(1,r*0.22);
  g.strokeStyle='rgba(8,12,20,0.9)';
  g.stroke();
  g.restore();
}

function drawMapRobot(){
  drawMapPoiOn('mappoi','mapcv');
  drawMapPoiOn('mapbigpoi','mapbigimg');
  drawMapRobotOn('maprobot','mapcv');
  drawMapRobotOn('mapbigrobot','mapbigimg');
  drawInitPoseMark();
}
// 全屏看地图：建图时想看清细节；同时把点击位置换算成 map 系米制坐标，
// 免去肉眼估数。换算参数来自探针 /map/meta（resolution/origin/宽高/车位姿）。
let mapMeta=null, mapMetaAt=0, mapMetaBusy=false;
let lastRobotKey='';
// minMs>0 时做节流：/api/state 每 500ms 拉一次，每次都打 /map/meta 会白烧探针。
// 车标只需要 robot 字段（探针自己走 TF 取，很便宜），地图尺寸不会秒变。
async function refreshMapMeta(minMs){
  const now=Date.now();
  if(minMs>0 && now-mapMetaAt<minMs)return mapMeta;
  if(mapMetaBusy)return mapMeta;
  mapMetaBusy=true;
  try{mapMeta=await probeGet('/map/meta');mapMetaAt=Date.now();}
  catch(e){mapMeta=null;}
  finally{mapMetaBusy=false;}
  return mapMeta;
}
// 求出图片真正画在屏幕上的那块矩形。
// 卡片是 width:100% + aspect-ratio + object-fit:contain，元素框比图大，
// 按元素框算会整体偏移；contain 的缩放/居中规则必须还原出来。
function imgDrawnRect(img){
  const r=img.getBoundingClientRect();
  const bx=img.clientLeft, by=img.clientTop;      // 去掉边框
  const cw=Math.max(1,r.width-bx*2), ch=Math.max(1,r.height-by*2);
  const nw=img.naturalWidth||1, nh=img.naturalHeight||1;
  const k=Math.min(cw/nw,ch/nh);                  // contain: 取较小缩放
  const dw=nw*k, dh=nh*k;
  return {left:r.left+bx+(cw-dw)/2, top:r.top+by+(ch-dh)/2,
          width:dw, height:dh, elLeft:r.left, elTop:r.top};
}
// 屏幕坐标 -> 栅格像素 -> map 系米制。
// 取整到像素而不是给连续值：PNG 每个像素代表一格，取连续值会算出
// 图外半格的坐标，而且和 world_to_px 的 round() 对不上。
function mapClientToWorld(ev,img){
  const m=mapMeta;
  const d=imgDrawnRect(img);
  const fx=(ev.clientX-d.left)/d.width;
  const fy=(ev.clientY-d.top)/d.height;
  const px=Math.min(m.width-1,Math.max(0,Math.floor(fx*m.width)));
  const py=Math.min(m.height-1,Math.max(0,Math.floor(fy*m.height)));
  // 与 map_render.cpp 的 world_to_px 互逆：像素 i 的中心 = origin + i*res；
  // PNG 第 0 行在顶部、世界 y 向上，这里把 y 翻回来。
  return {x:m.origin_x+px*m.resolution,
          y:m.origin_y+(m.height-1-py)*m.resolution,
          lx:ev.clientX-d.elLeft, ly:ev.clientY-d.elTop};
}
// ---- 小卡片上的取点（不用全屏也能读数值）----
// 与全屏共用 mapClientToWorld，保证两处算出的坐标一模一样。
let mapCardPick=null,mapCardLocked=false;
function mapCardShow(ev,lock){
  const img=document.getElementById('mapcv');
  if(!mapMeta||!mapMeta.has_map||!img.naturalWidth)return;
  if(lock===true)mapCardLocked=true;
  else if(lock===false)mapCardLocked=false;
  else if(mapCardLocked)return;      // 已锁定：移动鼠标不再改数
  const w=mapClientToWorld(ev,img);
  mapCardPick=w;
  const mark=document.getElementById('mapcardmark');
  mark.style.display='block';
  mark.style.left=w.lx+'px';mark.style.top=w.ly+'px';
  document.getElementById('mapcardpos').textContent=
    mapWorldText(w)+(mapCardLocked?'  [已锁定，再点取消]':'');
}
function mapCardToGoal(){
  const el=document.getElementById('mapcardpos');
  const w=mapCardPick;
  if(!w){el.textContent='先在图上点一下选点';return;}
  document.getElementById('gx').value=w.x.toFixed(2);
  document.getElementById('gy').value=w.y.toFixed(2);
  // 图上点选出的是「位置」，朝向留空 = 由车端按「车->目标点」的方位角推断。
  // 硬填 0 会变成「到点后必须朝正东」，车会绕着走过去再转回来。
  document.getElementById('gyaw').value='';
  el.textContent='已填入导航目标 X '+w.x.toFixed(2)+' Y '+w.y.toFixed(2)+
    '（朝向留空 = 按行进方向）';
}
// 只把位置带过去。朝向必须单独给：重定位时车的当前位姿本身不可信，
// 拿它反推出来的角度只会把人带偏。
function mapCardToInitPose(){
  const el=document.getElementById('mapcardpos');
  const w=mapCardPick;
  if(!w){el.textContent='先在图上点一下选点';return;}
  ipSetPos(w);
  el.textContent='已设初始位置 X '+w.x.toFixed(2)+' Y '+w.y.toFixed(2)+
    '，朝向 '+(isFinite(ipYaw)?ipYaw.toFixed(0):'0')+'°（可用 ↺↻ 或拖黄箭头改）';
}
// 卡片交互只绑定一次：loadMapImg 只改 src，不重建元素。
function bindMapCard(){
  const img=document.getElementById('mapcv');
  if(!img||img.dataset.bound)return;
  img.dataset.bound='1';
  img.addEventListener('mousemove',e=>mapCardShow(e));
  // 单击在「锁定/解锁」之间切换，双击才放大，避免取点时误开全屏。
  img.addEventListener('click',e=>{
    // 初始位姿取点优先：点哪儿就放哪儿，不参与点位选中/锁定
    if(mapMeta&&mapMeta.has_map&&mapMeta.has_map&&img.naturalWidth){
      const wIP=mapClientToWorld(e,img);
      if(ipHandleClick(wIP)){mapCardShow(e,true);return;}
    }
    // 点在图钉上 = 选中该点位（比拖到列表里点更直觉）
    const hit=poiHitTest(e,img);
    if(hit){
      const i=poiPoints.indexOf(hit);
      if(i>=0){poiGoto(i);return;}
    }
    mapCardShow(e,!mapCardLocked);
  });
  img.addEventListener('dblclick',e=>{e.preventDefault();openMapBig();});
}
document.addEventListener('DOMContentLoaded',bindMapCard);
if(document.readyState!=='loading')bindMapCard();

// 只读：方位角只在显示时算，绝不写回 w.yaw_deg。
// 之前 w.yaw_deg 被就地改成"车->该点"的方位角，然后被当成初始朝向填进去，
// 结果重定位时车头全歪。
function mapWorldText(w){
  let t='X '+w.x.toFixed(2)+'  Y '+w.y.toFixed(2);
  const rb=mapMeta&&mapMeta.robot;
  if(rb){
    const dx=w.x-rb.x, dy=w.y-rb.y;
    w.bearing_deg=Math.atan2(dy,dx)*180/Math.PI;
    t+='  方位 '+w.bearing_deg.toFixed(1)+'°  距车 '+Math.hypot(dx,dy).toFixed(2)+' m';
  }
  return t;
}
// 全屏看地图：点图取坐标，Esc 或点空白关闭。
async function openMapBig(){
  let ov=document.getElementById('mapbig');
  if(!ov){
    ov=document.createElement('div');ov.id='mapbig';
    ov.style.cssText='position:fixed;inset:0;background:rgba(6,8,12,.94);z-index:50;display:flex;flex-direction:column;align-items:center;justify-content:center;padding:16px';
    ov.innerHTML=
      '<div style="display:flex;gap:10px;align-items:center;margin-bottom:8px;color:var(--dim);font-size:13px;flex-wrap:wrap">'+
      '<span>实时地图</span>'+
      '<span id="mapbigpos" style="font:12px ui-monospace,monospace;color:var(--fg)">—</span>'+
      '<button style="width:auto;padding:3px 8px;margin:0;font-size:12px" onclick="mapBigToGoal()">填入导航目标</button>'+
      '<button style="width:auto;padding:3px 8px;margin:0;font-size:12px" onclick="mapBigToInitPose()">设初始位置</button>'+
      '<button style="width:auto;padding:3px 8px;margin:0;font-size:12px" onclick="ipArmNextClick()">点图取位置</button>'+
      '<button style="width:auto;padding:3px 8px;margin:0;font-size:12px;border-color:#2563eb;background:#1d4ed8;color:#fff" onclick="ipSend()">下发初始位姿</button>'+
      '<span>点图取位置 · 拖黄箭头转朝向 · ↑↓←→ 微调 · [ ] 转 5° · Esc 关闭</span></div>'+
      '<div id="mapbigwrap" style="position:relative;line-height:0">'+
      '<img id="mapbigimg" style="max-width:96vw;max-height:84vh;image-rendering:pixelated;border:1px solid var(--line);border-radius:8px;background:#0a0c11">'+
      '<canvas id="mapbigpoi" style="position:absolute;left:0;top:0;width:100%;height:100%;pointer-events:none"></canvas>'+
      '<canvas id="mapbigip" style="position:absolute;left:0;top:0;width:100%;height:100%;pointer-events:none"></canvas>'+
      '<canvas id="mapbigrobot" style="position:absolute;left:0;top:0;width:100%;height:100%;pointer-events:none"></canvas>'+
      '<div id="mapbigmark" style="position:absolute;display:none;width:12px;height:12px;margin:-6px 0 0 -6px;border:2px solid #ffc83c;border-radius:50%;box-shadow:0 0 0 1px #000;pointer-events:none"></div>'+
      '</div>';
    // 只有点到遮罩空白才关闭，点图/按钮不能关。
    ov.onclick=e=>{if(e.target===ov){ov.style.display='none';}};
    document.body.appendChild(ov);
    const img=document.getElementById('mapbigimg');
    img.style.cursor='crosshair';
    img.addEventListener('mousemove',e=>mapBigShow(e));
    img.addEventListener('click',e=>{
      if(mapMeta&&mapMeta.has_map&&mapMeta.has_map&&img.naturalWidth){
        const wIP=mapClientToWorld(e,img);
        if(ipHandleClick(wIP)){mapBigShow(e);return;}
      }
      const hit=poiHitTest(e,img);
      if(hit){
        const i=poiPoints.indexOf(hit);
        if(i>=0){poiGoto(i);mapBigShow(e);return;}
      }
      mapBigShow(e);
    });
    document.addEventListener('keydown',e=>{if(e.key==='Escape')ov.style.display='none';});
  }
  ov.style.display='flex';
  await refreshMapMeta();
  const big=document.getElementById('mapbigimg');
  big.onload=()=>{drawMapRobot();poiReload();};
  big.src='/probe/map.png?scale=3&robot=0&t='+Date.now();
  poiReload();
  // 建图时地图会长大，元数据和图片一起刷新，否则换算仍按旧原点/尺寸。
  if(window._mapBigTimer)clearInterval(window._mapBigTimer);
  window._mapBigTimer=setInterval(()=>{
    if(ov.style.display==='none'){clearInterval(window._mapBigTimer);window._mapBigTimer=null;return;}
    refreshMapMeta(0).then(drawMapRobot);
    document.getElementById('mapbigimg').src='/probe/map.png?scale=3&robot=0&t='+Date.now();
  },3000);
}
function mapBigShow(ev){
  const img=document.getElementById('mapbigimg');
  if(!mapMeta||!mapMeta.has_map||!img.naturalWidth)return;
  const w=mapClientToWorld(ev,img);
  const mark=document.getElementById('mapbigmark');
  mark.style.display='block';
  mark.style.left=w.lx+'px';mark.style.top=w.ly+'px';
  document.getElementById('mapbigpos').textContent=mapWorldText(w);
  window._mapPick=w;
}
function mapBigToGoal(){
  const w=window._mapPick;
  const el=document.getElementById('mapbigpos');
  if(!w){el.textContent='先在地图上点一下选点';return;}
  document.getElementById('gx').value=w.x.toFixed(2);
  document.getElementById('gy').value=w.y.toFixed(2);
  // 同上：朝向留空 = 按行进方向，不要硬填 0
  document.getElementById('gyaw').value='';
  el.textContent='已填入导航目标 X '+w.x.toFixed(2)+' Y '+w.y.toFixed(2)+
    '（朝向留空 = 按行进方向）';
}
function mapBigToInitPose(){
  const w=window._mapPick;
  const el=document.getElementById('mapbigpos');
  if(!w){el.textContent='先在地图上点一下选点';return;}
  ipSetPos(w);
  el.textContent='已设初始位置 X '+w.x.toFixed(2)+' Y '+w.y.toFixed(2)+
    '，朝向 '+(isFinite(ipYaw)?ipYaw.toFixed(0):'0')+'°';
}
async function refreshMap(){
  try{
    const s=await probeGet('/status');
    const run=s.mapping_running;
    await refreshMapMeta();
    document.getElementById('mapStart').disabled=!!run;
    document.getElementById('mapStop').disabled=!run;
    const age=s.map_age;
    const stack=s.stack_active?('整机栈运行'):(run?'整机栈已停':'整机栈已停!');
    document.getElementById('mapstat').textContent=(run?'● 建图运行中':'○ 建图未运行')+' · '+stack+' · '+
      (age!=null?('/map '+(age<30?age.toFixed(0)+'s 前':'已停更 '+age.toFixed(0)+'s')):'暂无 /map')+
      (s.save&&s.save.running?'  [保存中…]':(s.save&&s.save.code!=null?(s.save.code===0?'  [上次保存完成]':'  [上次保存失败]'):'')
      +(mapMeta&&mapMeta.has_map?'  · res '+mapMeta.resolution.toFixed(3)+' m/px 原点 '+mapMeta.origin_x.toFixed(2)+','+mapMeta.origin_y.toFixed(2):''));
    // 自主探索进度（探索节点 1Hz 发 /cerberus/explore/state，探针透传）。
    // 只在建图运行中显示：建图停掉后探针里还留着最后一帧，显示出来会误导。
    const ex=s.explore;
    if(run&&ex&&ex.state){
      const label={wait_map:'等 /map',stale_map:'地图超时',no_tf:'等 TF',wait_nav:'等 Nav2',
        robot_off_map:'车不在地图上',paused_mode:'已暂停（模式非 waypoint）',
        exploring:'探索中',goal_sent:'已下目标',retry_wait:'等导航就绪',
        no_frontier:'暂无边界',finished:'探索完成'}[ex.state]||ex.state;
      let t=' · 探索：'+label;
      if(ex.clusters!=null)t+=' 边界 '+ex.clusters;
      if(ex.goal&&ex.goal_x!=null)t+=' 目标('+Number(ex.goal_x).toFixed(1)+','+Number(ex.goal_y).toFixed(1)+')';
      if(ex.blacklist)t+=' 黑名单 '+ex.blacklist;
      if(ex.state==='finished')t+=' · 请点「保存」';
      document.getElementById('mapstat').textContent+=t;
    }
    const maps=s.maps||[];
    document.getElementById('maplist').innerHTML=maps.length?maps.map(m=>
      `<div style="display:flex;gap:6px;align-items:center;padding:2px 0">`+
      `<span style="flex:1">${m.name}</span>`+
      `<span style="color:var(--dim)">${m.has_posegraph?'位姿图':(m.has_grid?'栅格':'—')} ${tsStr(m.mtime)}</span>`+
      `<button style="width:auto;padding:3px 8px;margin:0;font-size:12px" onclick="useMap('${m.name}')">定位</button>`+
      `<button style="width:auto;padding:3px 8px;margin:0;font-size:12px" onclick="delMap('${m.name}')">删</button></div>`).join(''):
      '<span style="color:var(--dim)">maps/ 下暂无已保存地图</span>';
    loadMapImg(false,run);
  }catch(e){document.getElementById('mapstat').textContent='建图服务未连接（ros_probe 没起？）';}
}
// 用某张已保存地图定位：先停建图，提示用系统栈加载（posegraph 加载在 bringup 启动时选）
function useMap(n){document.getElementById('mapstat').textContent='定位加载需在启动时选地图：ros2 launch cerberus_bringup bringup.launch.py slam_map:=.../maps/'+n;}
// ---- 初始位姿（重定位：校正 map->odom）----------------------------------
// 取点与朝向分开：
//   位置  = 点地图 / 方向键微调 / 手填 X Y
//   朝向  = 拖图上的黄色箭头 / ↺↻ 按钮 / 用里程计 / 手填
// 朝向绝不能从"车->目标点"的方位角推：重定位时车在地图上的位姿本来就
// 是错的，拿它算出来的角度没有意义，而且那是"指向该点"不是车头朝向。
let ipPos = null;        // {x, y} 地图系米制
let ipYaw = 0;           // 度
let ipArmed = false;     // 下一次点地图 = 放位置（而不是选中点位）

function ipStepM(){      // 一格微调对应的米数
  const sel = document.getElementById('ipStep');
  const n = sel ? (parseFloat(sel.value) || 2) : 2;
  const res = (mapMeta && mapMeta.resolution) || 0.05;
  return n * res;
}
function ipValid(){
  return ipPos && isFinite(ipPos.x) && isFinite(ipPos.y) && isFinite(ipYaw);
}
// 控件 -> ipPos/ipYaw（用户手改了输入框）
function ipSyncFromInputs(){
  const x = parseFloat(document.getElementById('ipX').value);
  const y = parseFloat(document.getElementById('ipY').value);
  const w = parseFloat(document.getElementById('ipYaw').value);
  if (isFinite(x) && isFinite(y)) ipPos = {x: x, y: y};
  if (isFinite(w)) ipYaw = w;
}
// ipPos/ipYaw -> 控件 + 地图标记
function ipSyncToUI(){
  if (ipPos) {
    document.getElementById('ipX').value = ipPos.x.toFixed(3);
    document.getElementById('ipY').value = ipPos.y.toFixed(3);
  }
  document.getElementById('ipYaw').value = ((ipYaw % 360) + 540) % 360 - 180;
  drawInitPoseMark();
}
function ipSetPos(p){
  ipPos = {x: p.x, y: p.y};
  ipArmed = false;
  ipSyncToUI();
}
function ipNudge(dxCells, dyCells){
  if (!ipPos) {
    // 还没有位置时，微调按钮先当作"从当前位姿起步"
    ipFillCurrent(true);
    return;
  }
  const s = ipStepM();
  // dxCells/dyCells 是「屏幕上的格数」，屏幕 y 向下为正。
  // 地图 PNG 的 y 已经翻过一次，这里是世界系，所以屏幕 ↑(dy=-1) 要加 y。
  ipPos.x += dxCells * s;
  ipPos.y -= dyCells * s;   // dy=-1（屏幕向上）=> y 增加
  ipSyncToUI();
}
function ipYawStep(deg){
  if (!isFinite(ipYaw)) ipYaw = 0;
  ipYaw += deg;
  ipSyncToUI();
}
// 让车头朝向"车 -> 当前位置"的反方向：重定位时把车摆正对着已知道路，
// 比猜一个角度实用。车位姿本身可能不准，所以只是一个起点。
function ipYawTowardRobot(){
  const rb = mapMeta && mapMeta.robot;
  if (!rb || !ipPos) {
    document.getElementById('err').textContent = '先取位置，且要有当前位姿';
    return;
  }
  ipYaw = Math.atan2(rb.y - ipPos.y, rb.x - ipPos.x) * 180 / Math.PI;
  ipSyncToUI();
}
// 用里程计的实时朝向：重定位前后差的正是 map->odom 的旋转，
// 直接拿 odom yaw 当初始朝向，多数情况下比随手填一个准。
async function ipYawFromOdom(){
  try {
    const s = await (await fetch('/api/state', {cache: 'no-store'})).json();
    const od = s.pose && s.pose.odom;
    if (!od || od.yaw_deg == null) {
      document.getElementById('err').textContent = '拿不到里程计朝向';
      return;
    }
    ipYaw = od.yaw_deg;
    ipSyncToUI();
  } catch (e) {
    document.getElementById('err').textContent = '读取里程计失败';
  }
}
function ipFillCurrent(quiet){
  fetch('/api/state', {cache: 'no-store'}).then(r => r.json()).then(s => {
    const p = s.pose && s.pose.pose;
    if (!p) {
      if (!quiet) document.getElementById('err').textContent = '还没有 map 位姿（定位没在跑？）';
      return;
    }
    ipSetPos(p);
    ipYaw = p.yaw_deg || 0;
    ipSyncToUI();
  }).catch(() => {
    if (!quiet) document.getElementById('err').textContent = '读取当前位姿失败';
  });
}
function ipArmNextClick(){
  ipArmed = true;
  const el = document.getElementById('mapcardpos');
  if (el) el.textContent = '点地图上任意位置 = 设为初始位置';
}
// 地图点击入口：arm 状态下一律当作"放位置"，否则走原有的点位选中。
// 返回 true 表示这次点击已被初始位姿逻辑吃掉。
function ipHandleClick(w){
  if (!ipArmed) return false;
  ipSetPos(w);
  const el = document.getElementById('mapcardpos');
  if (el) el.textContent = '初始位置 X ' + w.x.toFixed(2) + ' Y ' + w.y.toFixed(2) + '（方向键微调）';
  return true;
}

// ---- 地图上的初始位姿标记：圆点 + 可拖的朝向箭头 -------------------------
// 与车标用同一套换算，保证和地图上看到的是一致的。
function ipWorldToScreen(img, w, yawDeg) {
  const m = mapMeta;
  if (!m || !m.has_map || !img.naturalWidth) return null;
  const d = imgDrawnRect(img);
  const box = img.getBoundingClientRect();
  const fx = (w.x - m.origin_x) / m.resolution / m.width;
  const fy = 1 - (w.y - m.origin_y) / m.resolution / (m.height - 1 || 1);
  const x = (d.left - box.left) + fx * d.width;
  const y = (d.top - box.top) + fy * d.height;
  if (!isFinite(x) || !isFinite(y)) return null;
  return {x: x, y: y, r: Math.max(10, Math.min(box.width, box.height) * 0.05)};
}
function drawInitPoseOn(cvId, imgId) {
  const cv = document.getElementById(cvId), img = document.getElementById(imgId);
  if (!cv || !img) return;
  if (cvId === 'mapbigip' && (!document.getElementById('mapbig') ||
      document.getElementById('mapbig').style.display === 'none')) return;
  const box = img.getBoundingClientRect();
  const W = Math.round(box.width), H = Math.round(box.height);
  if (W <= 0 || H <= 0) return;
  if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
  const g = cv.getContext('2d');
  g.clearRect(0, 0, W, H);
  if (!ipValid()) return;
  const s = ipWorldToScreen(img, ipPos, ipYaw);
  if (!s) return;
  const yaw = ipYaw * Math.PI / 180;
  g.save();
  g.translate(s.x, s.y);
  // 朝向箭头（黄），反向留一小截表示车尾
  g.beginPath();
  g.moveTo(Math.cos(-yaw) * s.r * 2.4, Math.sin(-yaw) * s.r * 2.4);
  g.lineTo(Math.cos(-yaw + 2.5) * s.r * 0.55, Math.sin(-yaw + 2.5) * s.r * 0.55);
  g.lineTo(Math.cos(-yaw - 2.5) * s.r * 0.55, Math.sin(-yaw - 2.5) * s.r * 0.55);
  g.closePath();
  g.fillStyle = 'rgba(255,200,60,0.95)';
  g.fill();
  g.lineWidth = Math.max(1, s.r * 0.2);
  g.strokeStyle = 'rgba(8,12,20,0.9)';
  g.stroke();
  g.beginPath();
  g.arc(0, 0, s.r * 0.5, 0, Math.PI * 2);
  g.fillStyle = '#ffc83c';
  g.fill();
  g.stroke();
  g.restore();
}
function drawInitPoseMark() {
  drawInitPoseOn('mapip', 'mapcv');
  drawInitPoseOn('mapbigip', 'mapbigimg');
}

// ---- 拖朝向 -------------------------------------------------------------
// 抓图上的黄箭头旋转，比按 5° 按钮快得多；拖动时实时预览角度。
let ipDrag = null;
function ipBindDrag(imgId) {
  const img = document.getElementById(imgId);
  if (!img || img.dataset.ipdrag) return;
  img.dataset.ipdrag = '1';
  const begin = e => {
    if (!ipValid()) return;
    const s = ipWorldToScreen(img, ipPos, ipYaw);
    if (!s) return;
    const box = img.getBoundingClientRect();
    const px = e.clientX - box.left, py = e.clientY - box.top;
    // 命中范围放宽到箭头长度，免得太难点中
    if (Math.hypot(px - s.x, py - s.y) > s.r * 3.2) return;
    ipDrag = {box: box, cx: s.x, cy: s.y};
    e.preventDefault();
    e.stopPropagation();
  };
  img.addEventListener('mousedown', begin);
  img.addEventListener('mousemove', e => {
    if (!ipDrag) return;
    const px = e.clientX - ipDrag.box.left, py = e.clientY - ipDrag.box.top;
    ipYaw = Math.atan2(-(py - ipDrag.cy), px - ipDrag.cx) * 180 / Math.PI;
    ipSyncToUI();
    e.preventDefault();
  });
  const stop = () => { ipDrag = null; };
  img.addEventListener('mouseup', stop);
  img.addEventListener('mouseleave', stop);
  document.addEventListener('mouseup', stop);
}

// ---- 下发 ---------------------------------------------------------------
// 关键：必须等 ack。面板的 /api/command 只保证"发进了 MQTT"，
// remote_bridge 是否接受要看 ack，否则失败也显示成功。
async function ipSend() {
  ipSyncFromInputs();
  const el = document.getElementById('mapcardpos');
  if (!ipValid()) {
    document.getElementById('err').textContent = '初始位姿：请先取位置或手填 X/Y';
    return;
  }
  const btn = document.getElementById('ipSendBtn');
  const setTip = t => { if (el) el.textContent = t; };
  if (btn) btn.disabled = true;
  setTip('下发中…');
  try {
    const r = await fetch('/api/command', {
      method: 'POST', headers: {'content-type': 'application/json'},
      body: JSON.stringify({command_type: 'localization.relocalize',
        payload: {x: ipPos.x, y: ipPos.y, yaw_deg: ipYaw, frame_id: 'map'}})
    });
    const j = await r.json().catch(() => ({}));
    if (!j.ok) {
      document.getElementById('err').textContent = '下发失败：' + (j.message || '面板未响应');
      setTip('下发失败');
      return;
    }
    if (!j.msg_id) { setTip('已发送（无回执编号）'); return; }
    const a = await waitAck(j.msg_id, 3000);
    if (!a) { setTip('已发送，但 3 秒内没收到回执'); return; }
    if (a.ok) {
      setTip('✓ 已下发 X ' + ipPos.x.toFixed(2) + ' Y ' + ipPos.y.toFixed(2) +
             ' 朝 ' + (((ipYaw % 360) + 540) % 360 - 180).toFixed(1) + '°，2 秒后看车标是否对位');
    } else {
      document.getElementById('err').textContent = '车端拒绝：' + (a.message || '未知原因');
      setTip('车端拒绝');
    }
  } catch (e) {
    document.getElementById('err').textContent = '下发异常：' + e;
    setTip('下发异常');
  } finally {
    if (btn) btn.disabled = false;
  }
}

// 绑定：输入框手改、方向键、步长
(function bindInitPose() {
  const once = () => {
    ['ipX', 'ipY', 'ipYaw'].forEach(id => {
      const el = document.getElementById(id);
      if (el && !el.dataset.bound) {
        el.dataset.bound = '1';
        el.addEventListener('input', () => { ipSyncFromInputs(); drawInitPoseMark(); });
      }
    });
    document.querySelectorAll('.ipwd').forEach(b => {
      if (b.dataset.bound) return;
      b.dataset.bound = '1';
      b.addEventListener('click', () => {
        const d = (b.dataset.d || '0,0').split(',').map(Number);
        ipNudge(d[0], d[1]);
      });
    });
    ipBindDrag('mapcv');
    ipBindDrag('mapbigimg');
  };
  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', once);
  else once();
})();

// 方向键：不需要点输入框，选完位置直接按就能微调
document.addEventListener('keydown', e => {
  if (!ipPos) return;
  const t = e.target || {};
  if (t.tagName === 'INPUT' || t.tagName === 'TEXTAREA' || t.tagName === 'SELECT') return;
  if (document.getElementById('poiDlg').style.display === 'flex') return;
  const step = ipStepM();
  let used = true;
  switch (e.key) {
    case 'ArrowUp':    ipNudge(0, 1);  break;
    case 'ArrowDown':  ipNudge(0, -1); break;
    case 'ArrowLeft':  ipNudge(-1, 0); break;
    case 'ArrowRight': ipNudge(1, 0);  break;
    case '[':          ipYawStep(-5);  break;
    case ']':          ipYawStep(5);   break;
    default: used = false;
  }
  if (used) { e.preventDefault(); void step; }
}, {passive: false});

async function loadSystem(force){
  try{
    if(force)sysCache=null;
    if(!sysCache)sysCache=await probeGet('/system');
    const s=sysCache;const r=s.rates||{};
    document.getElementById('sys').innerHTML=Object.entries({
      模式:s.mode||'—',电池:s.battery?(s.battery.voltage!=null?s.battery.voltage.toFixed(2)+'V':'—'):'—',
      建图:s.mapping_running?'运行':'停止',
      雷达:r.scan_hz!=null?r.scan_hz+'Hz':'无',里程计:r.odom_hz!=null?r.odom_hz+'Hz':'无',
      相机:r.camera_hz!=null?r.camera_hz+'Hz':'无',
      节点:s.node_count,话题:s.topic_count,服务:s.service_count}).map(([k,v])=>`<b>${k}</b><span>${v==null?'—':v}</span>`).join('');
    document.getElementById('syslist').textContent=
      '节点:\\n  '+s.nodes.join('\\n  ')+'\\n\\n话题:\\n  '+s.topics.map(t=>t.name+'  ['+t.types.join(',')+']').join('\\n  ')+
      '\\n\\n服务:\\n  '+s.services.join('\\n  ');
  }catch(e){document.getElementById('sys').innerHTML='<b>探针</b><span>未连接</span>';}
}
setInterval(poll,500); poll();
setInterval(refreshMap,6000); refreshMap();
setInterval(()=>loadSystem(false),8000); loadSystem(false);
setInterval(()=>loadModules(false),4000); loadModules(false);
// 功能健康看板：3 秒一次（健康状态是秒级变化的，没必要跟 500ms 轮询）
// 同时驱动折叠标题上的「N 项异常」与顶栏的功能状态。
initGroups();
startHealth();
</script></body></html>
"""


# --------------------------------------------------------------- 手机端
# 设计目标只有一个：站在车边、一手拿手机时，拇指能够到全部必要操作。
#   * 一屏不滚动：视频在上，驾驶区在下，急停永远在右下角。
#   * 摇杆拖动 = 连续速度，松手 = 立刻 0 速度 + 退出接管（车端还有 0.5s 看门狗）。
#   * 整机栈没起时，摇杆位置直接变成"启动整机"——现场的第一个动作就是起栈。
#   * 急停点一下就停；解除要长按 1 秒，防误触。
# 这里刻意不复用桌面页的十几张卡片：小屏上信息密度就是负担。
MOBILE_PAGE = """<!doctype html>
<html lang="zh-CN"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="theme-color" content="#0a0c11">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
<meta name="apple-mobile-web-app-title" content="Cerberus">
<link rel="manifest" href="/m.webmanifest">
<link rel="icon" href="/m/icon.svg">
<link rel="apple-touch-icon" href="/m/icon.svg">
<title>Cerberus 遥控</title>
<style>
 :root{--bg:#0a0c11;--card:#161b24;--fg:#e6e9ef;--dim:#8b93a7;--line:#252c3d;
  --ok:#3fb950;--bad:#f85149;--warn:#d29922;--accent:#4c8dff;
  --stick:min(44vw,30vh,200px)}
 *{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
 html,body{height:100%;margin:0;overflow:hidden;overscroll-behavior:none;
  background:var(--bg);color:var(--fg);
  font:15px/1.4 system-ui,-apple-system,"Segoe UI",sans-serif;
  user-select:none;-webkit-user-select:none}
 #app{display:grid;height:100%;
  /* 竖屏两列：摇杆在左下、急停在右下。横屏改成三列（见文末 media） */
  grid-template-areas:"bar bar" "view view" "deck side";
  grid-template-columns:minmax(0,1fr) auto;
  grid-template-rows:auto minmax(0,1fr) auto;
  padding:env(safe-area-inset-top) env(safe-area-inset-right) env(safe-area-inset-bottom) env(safe-area-inset-left)}
 /* ---------- 顶栏 ---------- */
 header{grid-area:bar;display:flex;align-items:center;gap:8px;padding:8px 12px 4px;min-height:34px}
 #dot{width:10px;height:10px;border-radius:50%;background:var(--bad);
  box-shadow:0 0 8px currentColor;flex:none;transition:background .2s}
 #dot.ok{background:var(--ok)}
 /* MQTT 通但整机没起：命令发得出去没人收，紫黄而不是绿 */
 #dot.warn{background:var(--warn)}
 #conn{font-size:13px;color:var(--dim)}
 .pill{font:12px/1 ui-monospace,monospace;color:var(--dim);padding:4px 9px;
  border:1px solid var(--line);border-radius:20px;background:var(--card);white-space:nowrap}
 #moreBtn{margin-left:auto;width:38px;height:34px;border-radius:10px;border:1px solid var(--line);
  background:var(--card);color:var(--fg);font-size:18px;line-height:1;padding:0}
 #lockbar{position:fixed;top:calc(46px + env(safe-area-inset-top));left:50%;
  transform:translateX(-50%);z-index:6;padding:5px 14px;border-radius:20px;
  background:#3b0d0d;border:1px solid #b91c1c;
  color:#fecaca;font-size:12px;font-weight:600;white-space:nowrap}
 #lockbar[hidden]{display:none}
 body.locked #view{box-shadow:inset 0 0 0 3px #b91c1c}
 /* ---------- 视频 ---------- */
 #view{grid-area:view;position:relative;min-height:0;background:#000;
  display:flex;align-items:center;justify-content:center;overflow:hidden}
 #cam{display:block;width:100%;height:auto;max-height:100%;object-fit:contain}
 #camtip{position:absolute;left:50%;top:50%;transform:translate(-50%,-50%);
  font-size:13px;color:var(--dim);text-align:center;padding:0 20px}
 #chips{position:absolute;left:10px;right:10px;bottom:10px;display:flex;gap:6px;
  pointer-events:none;flex-wrap:wrap}
 .chip{background:rgba(10,12,17,.75);border:1px solid var(--line);border-radius:20px;
  padding:4px 10px;font:12px/1 ui-monospace,monospace;color:var(--dim)}
 .chip.warn{color:#fbbf24;border-color:#b45309}
 .chip.danger{color:#f87171;border-color:#b91c1c}
 #fsBtn{position:absolute;top:8px;right:8px;width:36px;height:32px;border-radius:9px;
  border:1px solid var(--line);background:rgba(10,12,17,.75);color:var(--fg);font-size:13px;padding:0}
 /* ---------- 驾驶区 ---------- */
 #deck{grid-area:deck;position:relative;display:flex;align-items:center;
  justify-content:center;min-width:0;padding:8px 6px 16px 14px}
 #stickzone{position:relative;display:flex;flex-direction:column;
  align-items:center;gap:7px;min-width:0}
 /* ---------- 八方向键 ---------- */
 .dpad{display:grid;grid-template-columns:repeat(3,1fr);
  grid-template-rows:repeat(3,1fr);gap:3px;touch-action:none}
 .dpad i{display:flex;align-items:center;justify-content:center;
  border-radius:11px;border:1px solid #2b3346;font-style:normal;
  font-size:clamp(13px,3.8vw,19px);color:#7f8899;
  background:radial-gradient(circle at 50% 38%,#1b2230,#10141c 74%);
  box-shadow:inset 0 0 10px rgba(76,141,255,.06)}
 .dpad i.hub{border:1px dashed #232a38;background:transparent;box-shadow:none}
 .dpad i.on{background:#173a5c;border-color:var(--accent);color:#cfe2ff}
 .dpad.off{opacity:.32}
 #dpad{width:var(--stick);height:var(--stick)}
 #stickhint{font-size:11px;color:var(--dim)}
 #spd{font:11px/1 ui-monospace,monospace;color:var(--dim)}
 #side{grid-area:side;display:flex;flex-direction:column;gap:9px;
  justify-content:center;width:min(30vw,118px);padding:8px 14px 16px 6px}
 .estop{width:100%;aspect-ratio:1;border-radius:50%;padding:0;
  border:2px solid #b91c1c;color:#fff;font-weight:800;
  background:radial-gradient(circle at 50% 34%,#ef4444,#8f1414 80%);
  display:flex;flex-direction:column;align-items:center;justify-content:center;gap:2px;
  box-shadow:0 8px 22px rgba(239,68,68,.3);touch-action:none}
 .estop .big{font-size:clamp(19px,5.6vw,25px);letter-spacing:.1em}
 .estop .sub{font-size:9.5px;font-weight:500;opacity:.85;letter-spacing:.02em}
 .estop:active{transform:translateY(2px)}
 .estop.unlock{border-color:#2563eb;
  background:radial-gradient(circle at 50% 34%,#3b82f6,#1d4ed8 80%);
  box-shadow:0 8px 22px rgba(59,130,246,.3)}
 .estop.holding{animation:hold 1s linear forwards}
 @keyframes hold{
  from{box-shadow:0 0 0 0 rgba(76,141,255,.75)}
  to{box-shadow:0 0 0 16px rgba(76,141,255,0)}}
 #gears{display:grid;grid-template-columns:1fr 1fr 1fr;gap:6px}
 #gears.off{opacity:.4}
 .gear{padding:11px 0;border-radius:10px;border:1px solid #2d3446;background:#1a2130;
  color:var(--fg);font-size:13px}
 .gear.on{background:#173a5c;border-color:var(--accent);color:#cfe2ff}
 .gear:disabled{cursor:not-allowed}
 /* 整机没起时盖住摇杆，但不挡急停 */
 #bootmask{position:absolute;inset:0;z-index:3;border-radius:16px;
  background:rgba(10,12,17,.94);border:1px solid var(--line);
  display:flex;flex-direction:column;align-items:center;justify-content:center;
  gap:7px;padding:12px;text-align:center}
 #bootmask[hidden]{display:none}
 #bootmask b{font-size:15px}
 #bootmask p{margin:0;font-size:12px;color:var(--dim);line-height:1.45;max-width:26em}
 #bootmask button{padding:12px 28px;border-radius:12px;
  border:1px solid #2b6a3a;background:#14321c;color:#cdeccd;font-size:15px;font-weight:600}
 #bootmask button:disabled{opacity:.55}
 #bootmsg{font:11px/1.4 ui-monospace,monospace;color:var(--warn);min-height:1em}
 /* ---------- 提示 ---------- */
 #toast{position:fixed;top:46px;left:50%;transform:translate(-50%,-10px);z-index:60;
  max-width:88vw;padding:9px 14px;border-radius:12px;
  background:#1d1215;border:1px solid #4a2229;color:#ffc9c2;font-size:13px;
  opacity:0;pointer-events:none;transition:opacity .18s,transform .18s}
 #toast.show{opacity:1;transform:translate(-50%,0)}
 /* ---------- 抽屉 ---------- */
 #sheet{position:fixed;inset:0;z-index:50;display:flex;align-items:flex-end;
  background:rgba(4,6,10,.62);backdrop-filter:blur(2px)}
 #sheet[hidden]{display:none}
 .sheetbox{width:100%;max-height:88vh;overflow:auto;background:var(--card);
  border-top:1px solid var(--line);border-radius:18px 18px 0 0;
  padding:14px 16px calc(18px + env(safe-area-inset-bottom));
  display:flex;flex-direction:column;gap:9px}
 .shd{display:flex;align-items:center;margin-bottom:2px}
 .shd b{flex:1;font-size:15px}
 .shd button{width:34px;height:30px;border-radius:9px;border:1px solid var(--line);
  background:#1a2130;color:var(--fg);font-size:15px;padding:0}
 .srow{display:flex;align-items:baseline;gap:8px;margin-top:4px}
 .srow b{font-size:12px;letter-spacing:.08em;color:var(--dim);font-weight:600}
 .srow span{font-size:11px;color:#5f6b80}
 .mgrid{display:grid;grid-template-columns:repeat(3,1fr);gap:7px}
 .mgrid button{padding:11px 0;border-radius:10px;border:1px solid #2d3446;
  background:#1a2130;color:var(--fg);font-size:13px}
 .mgrid button.on{background:#173a5c;border-color:var(--accent);color:#cfe2ff}
 .grow{display:grid;grid-template-columns:1fr 1fr 1fr;gap:7px}
 .grow input{width:100%;padding:10px 8px;border-radius:10px;border:1px solid #2d3446;
  background:#11161f;color:var(--fg);font:13px ui-monospace,monospace;text-align:center}
 .brow{display:grid;grid-template-columns:1fr 1fr;gap:7px}
 .brow button{padding:11px 4px;border-radius:10px;border:1px solid #2d3446;
  background:#1a2130;color:var(--fg);font-size:13px}
 .brow button.on{background:#173a5c;border-color:var(--accent);color:#cfe2ff}
 .brow .danger{background:#3d1519;border-color:#7d2027;color:#ffc9c2}
 .brow a{display:flex;align-items:center;justify-content:center;text-decoration:none;
  padding:11px 4px;border-radius:10px;border:1px solid #2d3446;background:#1a2130;
  color:var(--fg);font-size:13px}
 #say{width:100%;padding:10px;border-radius:10px;border:1px solid #2d3446;
  background:#11161f;color:var(--fg);font:14px/1.5 inherit;resize:none}
 #info{font:11px/1.6 ui-monospace,monospace;color:#5f6b80}
 /* ---------- 页签 ---------- */
 #tabs{display:flex;gap:2px;background:var(--card);border:1px solid var(--line);
  border-radius:9px;padding:2px;flex:none}
 #tabs button{border:0;background:transparent;color:var(--dim);font-size:12.5px;
  padding:5px 11px;border-radius:7px;line-height:1.2}
 #tabs button.on{background:#173a5c;color:#cfe2ff}
 @media (max-width:470px){#rtt{display:none}
  #tabs button{padding:5px 8px;font-size:12px}}
 /* ---------- 建图页 ---------- */
 #mapview{display:none;grid-area:2/1/4/3;position:relative;min-height:0;
  overflow:hidden;background:#0a0c11;touch-action:none}
 body[data-tab="map"] #mapview{display:block}
 body[data-tab="map"] #view,body[data-tab="map"] #deck,
  body[data-tab="map"] #side{display:none}
 #mapstage{position:absolute;left:0;top:0;transform-origin:0 0}
 #mapstage canvas{position:absolute;left:0;top:0;display:block;
  image-rendering:pixelated}
 #mapov{pointer-events:none}
 #maptip{position:absolute;left:50%;top:50%;transform:translate(-50%,-50%);
  font-size:13px;color:var(--dim);text-align:center;padding:0 24px}
 #maptip[hidden]{display:none}
 #mapchips{position:absolute;left:8px;top:8px;right:8px;display:flex;gap:6px;
  flex-wrap:wrap;pointer-events:none}
 #mapbar{position:absolute;left:8px;right:8px;bottom:8px;display:grid;
  grid-template-columns:1fr 1fr 1fr 1fr 46px;gap:6px}
 #mapbar button{padding:13px 4px;border-radius:11px;border:1px solid #2d3446;
  background:rgba(22,27,36,.93);color:var(--fg);font-size:13.5px;
  backdrop-filter:blur(6px);-webkit-backdrop-filter:blur(6px)}
 #mapbar button:disabled{opacity:.42}
 #mapbar #mbStart{border-color:#2b6a3a;background:rgba(20,50,28,.93);color:#cdeccd}
 #mapbar #mbStop{border-color:#7d2027;background:rgba(61,21,25,.93);color:#ffc9c2}
 #mapbar #mbFit{font-size:15px;padding:13px 0}
 /* 手动建图时的浮层：左摇杆、右急停，半透明盖在地图上 */
 #mdpad{position:absolute;left:12px;bottom:76px;z-index:4;
  width:min(40vw,150px);height:min(40vw,150px)}
 #mdpad[hidden]{display:none}
 #mdpad.off{opacity:.32}
 #mdpad i{background:radial-gradient(circle at 50% 38%,rgba(27,34,48,.86),rgba(16,20,28,.72) 74%)}
 #mestop{position:absolute;right:12px;bottom:76px;width:min(27vw,96px);
  height:min(27vw,96px);z-index:4}
 #mestop[hidden]{display:none}
 #mestop .big{font-size:clamp(14px,4vw,18px);letter-spacing:.04em}
 /* ---------- 横屏：左摇杆 / 中画面 / 右急停 ---------- */
 /* 手机横握时拇指在左右两端，摇杆必须落在左手边；
    以前是「左视频 + 右控制」，摇杆跑到右半屏，左手根本够不到。 */
 @media (orientation:landscape){
  #app{grid-template-areas:"bar bar bar" "deck view side";
   grid-template-columns:auto auto auto;
   grid-template-rows:auto minmax(0,1fr);
   justify-content:center}
  :root{--stick:min(34vh,30vw,190px)}
  /* 宽度由 layoutVideo() 按真实宽高比算好写死（下面的 60vw 只是 JS 未跑时的兜底）。
     不能用 auto 轨道 + aspect-ratio：空间不足时轨道会重叠，实测 640x360
     下急停被视频盖住（elementFromPoint 命中 canvas）。 */
  #view{height:100%;width:60vw}
  #deck{padding:10px 6px 10px 14px}
  #side{width:min(22vw,116px);padding:10px 14px 10px 6px}
  #mapview{grid-area:2/1/3/4}
 }
 /* ---------- Field console: touch-first phone layout ---------- */
 :root{--bg:#08151d;--card:#11232c;--fg:#eef7f7;--dim:#a5bac1;
   --line:#2b444e;--ok:#61ddb2;--bad:#ff716d;--warn:#f5c46b;
   --accent:#63decf;--stick:min(44vw,30dvh,200px)}
 html,body{height:100%;height:100dvh;background:#08151d}
 body{background:radial-gradient(ellipse at 50% 40%,#142b34 0%,#08151d 74%)}
 #app{height:100%;height:100dvh;padding:
   env(safe-area-inset-top) env(safe-area-inset-right)
   env(safe-area-inset-bottom) env(safe-area-inset-left)}
 header{min-height:48px;padding:7px 13px 6px;
   background:rgba(9,23,30,.97);border-bottom:1px solid rgba(137,181,190,.15)}
 #dot{box-shadow:0 0 0 4px rgba(255,113,109,.14),0 0 13px currentColor}
 #dot.ok{box-shadow:0 0 0 4px rgba(97,221,178,.14),0 0 13px currentColor}
 .pill{padding:6px 10px;background:#172d37;border-color:#35515b}
 #tabs{background:#10212a;border-color:#2b444e}
 #tabs button{min-height:34px;padding:6px 12px}
 #tabs button.on{background:#17554e;color:#d9fff8}
 #moreBtn{width:40px;height:36px;background:#172d37;border-color:#35515b}
 #view{background:radial-gradient(ellipse at center,#12242c,#050b0f 76%);
   box-shadow:inset 0 0 0 1px rgba(137,181,190,.16)}
 #cam{max-width:100%;max-height:100%}
 #camtip{max-width:80%;padding:14px 18px;border:1px solid rgba(137,181,190,.17);
   border-radius:14px;background:rgba(11,25,32,.78);backdrop-filter:blur(8px);
   color:#c1d1d5;line-height:1.55}
 #chips{left:12px;right:12px;bottom:12px}
 .chip{padding:7px 11px;background:rgba(9,23,30,.9);
   border-color:rgba(137,181,190,.28);color:#d4e2e4}
 .chip.warn{color:#ffe0a2;border-color:#9c7737}
 .chip.danger{color:#ffd0cd;border-color:#a74b49}
 #fsBtn{width:40px;height:38px;background:rgba(12,28,36,.88);border-color:#3a5964}
 #deck{padding:9px 5px calc(12px + env(safe-area-inset-bottom)) 10px;
   border:1px solid rgba(137,181,190,.2);border-right:0;border-radius:20px 0 0 20px;
   background:linear-gradient(145deg,#142a34,#10212a);
   box-shadow:0 14px 36px rgba(0,0,0,.24)}
 #side{width:min(30vw,126px);padding:9px 12px calc(12px + env(safe-area-inset-bottom)) 4px;
   border:1px solid rgba(137,181,190,.2);border-left:0;border-radius:0 20px 20px 0;
   background:linear-gradient(215deg,#142a34,#10212a);
   box-shadow:0 14px 36px rgba(0,0,0,.24)}
 #stickzone{gap:8px}
 #stickhint{font-size:11px;color:#c1d1d5}
 #spd{color:#e1eeee}
 .dpad{gap:5px}
 .dpad i{border-radius:13px;border-color:#38545e;
   background:linear-gradient(145deg,#263f49,#172d36);
   color:#c0d2d6;box-shadow:inset 0 1px 0 rgba(255,255,255,.06),0 4px 10px rgba(0,0,0,.18)}
 .dpad i.hub{border-color:rgba(97,221,178,.32);background:rgba(97,221,178,.06)}
 .dpad i.on{background:#17685e;border-color:#71ead3;color:#f0fffc;
   box-shadow:0 0 0 2px rgba(99,222,207,.14),inset 0 1px 0 rgba(255,255,255,.12)}
 .estop{border:2px solid #ff8a84;
   background:radial-gradient(circle at 50% 29%,#ff817b,#a9272b 82%);
   box-shadow:0 9px 25px rgba(255,93,88,.25),inset 0 1px 0 rgba(255,255,255,.25)}
 .estop.unlock{border-color:#8bc5ff;
   background:radial-gradient(circle at 50% 29%,#69b3ff,#205bb0 82%)}
 .estop .sub{font-size:10px}
 #gears{gap:5px}
 .gear{min-height:42px;border-color:#38545e;background:#19303a;color:#e2eeee}
 .gear.on{background:#17554e;border-color:#63decf;color:#e8fffb}
 #bootmask{background:rgba(8,21,29,.97);border-color:#38545e}
 #bootmask button{min-height:46px;background:linear-gradient(180deg,#24664e,#194b39);
   border-color:#4aa780;color:#effff8}
 #toast{top:calc(52px + env(safe-area-inset-top));background:#321e20;
   border-color:#865052;box-shadow:0 10px 30px rgba(0,0,0,.32)}
 .sheetbox{background:#11232c;border-color:#35515b;box-shadow:0 -18px 50px rgba(0,0,0,.42)}
 .sheetbox button,.sheetbox a{min-height:46px}
 .sheetbox input,.sheetbox textarea{border-color:#38545e;background:#0d1c24;color:var(--fg)}
 .sheetbox input:focus,.sheetbox textarea:focus{outline:2px solid var(--accent);outline-offset:1px}
 .shd{padding-bottom:6px;border-bottom:1px solid rgba(137,181,190,.16)}
 .shd b{font-size:16px}
 .srow{margin-top:7px}
 .srow b{color:#d8e6e8}
 .mgrid button,.brow button,.brow a{background:#1a303a;border-color:#38545e}
 .mgrid button.on,.brow button.on{background:#17554e;border-color:#63decf;color:#e8fffb}
 .brow .danger{background:#542629;border-color:#a74b49;color:#ffe4e2}
 #info{color:#9bb0b9}
 #mapview{background:#08151d}
 #mapchips .chip{box-shadow:0 5px 16px rgba(0,0,0,.25)}
 #mapbar{bottom:calc(10px + env(safe-area-inset-bottom))}
 #mapbar button{min-height:48px;background:rgba(17,35,44,.96);border-color:#38545e}
 #mapbar #mbStart{background:rgba(30,91,66,.97);border-color:#4aa780}
 #mapbar #mbStop{background:rgba(80,34,38,.97);border-color:#a74b49}
 #mdpad i{background:linear-gradient(145deg,rgba(38,63,73,.96),rgba(23,45,54,.96))}
 @media(max-width:360px){
   :root{--stick:min(42vw,28dvh,160px)}
   header{gap:6px;padding-left:9px;padding-right:9px}
   #conn{font-size:12px}
   #tabs button{padding-left:7px;padding-right:7px}
   #side{width:29vw;padding-right:8px}
   #deck{padding-left:6px}
 }
 @media(max-height:650px) and (orientation:portrait){
   :root{--stick:min(46vw,25dvh,150px)}
   #deck,#side{padding-top:5px;padding-bottom:calc(8px + env(safe-area-inset-bottom))}
   #side{gap:6px}
   .gear{min-height:36px;padding:7px 0}
 }
 @media (orientation:landscape){
   :root{--stick:min(34dvh,30vw,190px)}
   #view{border-radius:16px;overflow:hidden;
     box-shadow:0 0 0 1px rgba(137,181,190,.2),0 12px 34px rgba(0,0,0,.28)}
   #deck,#side{padding-top:8px;padding-bottom:calc(8px + env(safe-area-inset-bottom))}
 }
   /* ---------- Clear touch console ---------- */
   :root{color-scheme:light;--bg:#edf2f3;--card:#fff;--fg:#18313b;
     --dim:#5b7078;--line:#d3dfe2;--ok:#16815e;--bad:#c43d3d;
     --warn:#956300;--accent:#087f82}
   html,body{background:#edf2f3;color:#18313b}
   header{background:#fff;border-bottom-color:#d3dfe2;box-shadow:0 1px 4px rgba(24,52,62,.08)}
   #conn{color:#526870}
   .pill{background:#f4f7f8;border-color:#d3dfe2;color:#405963}
   #tabs{background:#f2f6f7;border-color:#d3dfe2}
   #tabs button{color:#526870}
   #tabs button.on{background:#dff2ef;color:#145d58}
   #moreBtn{background:#f4f7f8;border-color:#d3dfe2;color:#29434c}
   #view{background:#071116;box-shadow:inset 0 0 0 1px rgba(33,62,70,.2)}
   #camtip{background:rgba(12,28,35,.86);border-color:rgba(220,235,237,.18);color:#e2eeee}
   .chip{background:rgba(12,28,35,.88);border-color:#45606a;color:#e2eeee}
   #fsBtn{background:rgba(12,28,35,.9);border-color:#45606a;color:#fff}
   #deck,#side{border:1px solid #d3dfe2;border-radius:16px;
     background:#fff;box-shadow:0 4px 16px rgba(24,52,62,.08)}
   #stickhint{color:#526870}
   #spd{color:#36515b}
   .dpad i{border-color:#cad8dc;background:linear-gradient(145deg,#f8fbfc,#e8eff1);
     color:#36515b;box-shadow:inset 0 1px 0 #fff,0 2px 5px rgba(24,52,62,.08)}
   .dpad i.hub{border-color:#9eb8bd;background:#f2f7f7}
   .dpad i.on{background:#d8f0eb;border-color:#39a391;color:#145d58}
   .gear{background:#f4f7f8;border-color:#d3dfe2;color:#29434c}
   .gear.on{background:#dff2ef;border-color:#56aaa1;color:#145d58}
   .estop{border-color:#e27a76;background:radial-gradient(circle at 50% 29%,#ed615d,#b83232 82%)}
   .estop.unlock{border-color:#6da8dc;background:radial-gradient(circle at 50% 29%,#4a91d2,#2361a2 82%)}
   .sheetbox{background:#fff;border-color:#d3dfe2}
   .shd{border-color:#e0e8e9}
   .sheetbox button,.sheetbox a{background:#f5f8f9;border-color:#d3dfe2;color:#29434c}
   .sheetbox input,.sheetbox textarea{background:#fff;border-color:#cbdadd;color:#18313b}
   .mgrid button.on,.brow button.on{background:#dff2ef;border-color:#56aaa1;color:#145d58}
   .brow .danger{background:#fff0ef;border-color:#e4b3b0;color:#a93232}
   #info{color:#60747c}
   @media(orientation:landscape){
     #deck,#side{border-radius:16px}
   }
</style></head><body data-tab="drive">
<div id="app">
 <header>
  <div id="dot"></div><span id="conn">连接中</span>
  <div id="tabs">
   <button data-tab="drive" class="on">驾驶</button>
   <button data-tab="map">建图</button>
  </div>
  <span id="mode" class="pill">—</span><span id="rtt" class="pill">—</span>
  <button id="moreBtn" aria-label="更多">⋯</button>
 </header>
 <div id="lockbar" hidden>急停锁存 · 车辆不会移动</div>

 <div id="view">
  <canvas id="cam" width="320" height="240"></canvas>
  <div id="camtip">画面连接中…</div>
  <div id="chips"><span class="chip" id="chRadar">雷达 —</span>
   <span class="chip" id="chBatt">电量 —</span></div>
  <button id="fsBtn" aria-label="全屏">⛶</button>
 </div>

 <div id="deck">
  <div id="stickzone">
   <div id="dpad" class="dpad">
    <i data-dir="fl">↖</i><i data-dir="f">▲</i><i data-dir="fr">↗</i>
    <i data-dir="l">◀</i><i class="hub"></i><i data-dir="r">▶</i>
    <i data-dir="bl">↙</i><i data-dir="b">▼</i><i data-dir="br">↘</i>
   </div>
   <div id="stickhint">按住方向 · 松手即停</div>
   <div id="spd">0.00 m/s · 0.00 rad/s</div>
   <div id="bootmask" hidden>
    <b>整机未启动</b>
    <p id="boottip">语音和遥控都在整机栈里，栈没起就都不响应。</p>
    <button id="bootBtn">启动整机</button>
    <p id="bootmsg"></p>
   </div>
  </div>
 </div>
 <div id="side">
  <button id="estopBtn" class="estop">
   <span class="big">急停</span><span class="sub">点一下就停</span>
  </button>
  <div id="gears">
   <button class="gear" data-gear="slow">慢</button>
   <button class="gear on" data-gear="mid">中</button>
   <button class="gear" data-gear="fast">快</button>
  </div>
 </div>

 <div id="mapview">
  <div id="mapstage">
   <canvas id="mapimg"></canvas>
   <canvas id="mapov"></canvas>
  </div>
  <div id="maptip">暂无地图</div>
  <div id="mapchips">
   <span class="chip" id="cmSize">地图 —</span>
   <span class="chip" id="cmScan">已知 —</span>
   <span class="chip" id="cmExp" hidden>—</span>
   <span class="chip" id="cmSys">—</span>
  </div>
  <div id="mdpad" class="dpad" hidden>
   <i data-dir="fl">↖</i><i data-dir="f">▲</i><i data-dir="fr">↗</i>
   <i data-dir="l">◀</i><i class="hub"></i><i data-dir="r">▶</i>
   <i data-dir="bl">↙</i><i data-dir="b">▼</i><i data-dir="br">↘</i>
  </div>
  <button id="mestop" class="estop" hidden>
   <span class="big">急停</span><span class="sub">点一下就停</span>
  </button>
  <div id="mapbar">
   <button id="mbManual">手动扫</button>
   <button id="mbAuto">自主扫</button>
   <button id="mbStop" disabled>停止</button>
   <button id="mbSave" disabled>保存</button>
   <button id="mbFit" aria-label="复位视图">⤢</button>
  </div>
 </div>
</div>

<div id="toast"></div>

<div id="sheet" hidden>
 <div class="sheetbox">
  <div class="shd"><b>更多</b><button id="sheetX" aria-label="关闭">×</button></div>

  <div class="srow"><b>任务模式</b><span>跟随需相机+视觉+雷达</span></div>
  <div class="mgrid" id="modes">
   <button data-m="follow">跟随</button>
   <button data-m="waypoint">目标点</button>
   <button data-m="teleop">人工</button>
   <button data-m="idle">空闲</button>
   <button data-m="estop">软急停</button>
  </div>

  <div class="srow"><b>导航目标</b><span>map 坐标（米 / 度）</span></div>
  <div class="grow">
   <input id="gx" inputmode="decimal" value="1.0" aria-label="x">
   <input id="gy" inputmode="decimal" value="0.0" aria-label="y">
   <input id="gyaw" inputmode="decimal" value="" aria-label="朝向，留空按行进方向">
  </div>
  <div class="brow">
   <button id="goBtn">下发目标</button>
   <button id="cancelBtn">取消导航</button>
  </div>

  <div class="srow"><b>视频画质</b><span>4G 优先用流畅</span></div>
  <div class="brow">
   <button data-q="low">流畅 240p</button>
   <button data-q="mid">标准 360p</button>
  </div>

  <div class="srow"><b>人工播报</b><span>车上喇叭念出来</span></div>
  <textarea id="say" rows="2" placeholder="例如：请让一让，车要过去"></textarea>
  <div class="brow"><button id="sayBtn">播报</button><button id="sayClear">清空</button></div>

  <div class="srow"><b>运维</b><span>先急停再停栈</span></div>
  <div class="brow">
   <button id="stopStackBtn" class="danger">停止整机</button>
   <a href="/">桌面版</a>
  </div>
  <div id="info"></div>
 </div>
</div>

<script>
const $=id=>document.getElementById(id);
const LABEL={idle:'空闲',follow:'跟随',waypoint:'目标点',teleop:'人工',estop:'软急停'};
const SPEEDS={slow:[0.10,0.45],mid:[0.18,0.70],fast:[0.26,0.85]};
const GEAR_NAME={slow:'慢',mid:'中',fast:'快'};
const S={mqtt:false,stack:false,stackKnown:false,probe:true,mapping:false,
         estopRemote:false,estopLocal:false,mode:'',rtt:0,radar:null,batt:null,
         scanAge:null,explore:null,sys:null,acks:[]};
let TAB='drive';
/* 建图是手动还是自主：探针不回报这个，记在本地，刷新后仍能浮出摇杆 */
let mapManual=localStorage.getItem('cerb.mm')==='1';
let gear=localStorage.getItem('cerb.gear')||'mid';
if(!SPEEDS[gear])gear='mid';

/* ---------------- 小工具 ---------------- */
function estopLocked(){return S.estopRemote||S.estopLocal;}
function stackUp(){return S.stackKnown?S.stack:S.mqtt;}
let toastT=0;
function toast(msg,ms){
  const el=$('toast');
  el.textContent=msg;el.classList.add('show');
  if(toastT)clearTimeout(toastT);
  toastT=setTimeout(()=>el.classList.remove('show'),ms||3500);
}
async function post(path,body){
  let j={};
  try{
    const r=await fetch(path,{method:'POST',headers:{'content-type':'application/json'},
      body:JSON.stringify(body||{})});
    try{j=await r.json();}catch(e){j={};}
    if(j.ok===undefined)j.ok=r.ok;
  }catch(e){j={ok:false,message:'网络不通：'+e.message};}
  if(!j.ok&&j.message)toast(j.message,5000);
  return j;
}
/* MQTT publish 成功只代表“发出去了”。栈没起、被急停拦住、参数不合法时
   它照样返回 ok，所以关键命令必须等车端回执才算数。 */
function waitAck(msgId,ms){
  return new Promise(res=>{
    if(!msgId)return res(null);
    const t0=Date.now();
    const iv=setInterval(()=>{
      const hit=(S.acks||[]).find(a=>a.msg_id===msgId);
      if(hit){clearInterval(iv);res(hit);return;}
      if(Date.now()-t0>(ms||2600)){clearInterval(iv);res(null);}
    },250);
  });
}
async function cmd(ctype,payload,opts){
  const j=await post('/api/command',{command_type:ctype,payload:payload||{}});
  if(!j.ok)return j;
  if(opts&&opts.noAck)return j;
  const a=await waitAck(j.msg_id,2600);
  if(!a){
    toast('未收到车端确认：'+ctype+
      (S.stackKnown&&!S.stack?'（整机未启动）':''),6000);
  }else if(a.ok===false){
    toast((a.message||'车端拒绝')+(a.code?(' ['+a.code+']'):''),7000);
  }else if(opts&&opts.okMsg){
    toast(opts.okMsg,3000);
  }
  return j;
}

/* ---------------- 顶栏 / 状态 ---------------- */
function paintBar(){
  /* 只连上 broker 不算「在线」：整机栈停了以后命令仍然发得出去，但没有
     任何节点消费它，绿点会把“按了没反应”变成完全无声的欺骗。 */
  const stackDown=S.stackKnown&&!S.stack;
  $('dot').className=!S.mqtt?'':(stackDown?'warn':'ok');
  $('conn').textContent=!S.mqtt?'离线':(stackDown?'整机已停':'在线');
  $('mode').textContent=LABEL[S.mode]||S.mode||'—';
  $('rtt').textContent=S.rtt>0?(S.rtt+' ms'):'—';
}
function paintChips(){
  /* 雷达不能只看 scan_min_m：雷达节点死掉以后，remote_bridge 里缓存的
     最小值会一直停在旧值上，界面就“看着挺正常”。真手段是看 scan_age_s。
     另外栈停着时整条 telemetry 都冻在最后一条旧消息上，字段会假装正常，
     所以要先把“栈没起”这个更强的事实摆在前面。 */
  const r=$('chRadar');
  const age=S.scanAge;
  const stackDown=S.stackKnown&&!S.stack&&!S.mapping;
  if(stackDown){
    r.textContent='雷达 已停';r.className='chip';
  }else if(age!=null&&age>5){
    r.textContent='雷达 离线 '+(age>=100?'':'('+Math.round(age)+'s)');
    r.className='chip danger';
  }else if(S.radar==null){
    r.textContent=age==null?'雷达 未连接':'雷达 无回波';
    r.className='chip'+(age==null?'':' warn');
  }else{
    r.textContent='最近 '+S.radar.toFixed(2)+' m';
    r.className='chip'+(S.radar<0.30?' danger':(S.radar<0.60?' warn':''));
  }
  $('chBatt').textContent=S.batt==null?'电量 —':('电压 '+S.batt.toFixed(1)+' V');
}
function paintEstop(){
  const locked=estopLocked();
  document.querySelectorAll('.estop').forEach(b=>{
    b.classList.toggle('unlock',locked);
    b.querySelector('.big').textContent=locked?'解除急停':'急停';
    b.querySelector('.sub').textContent=locked?'长按 1 秒':'点一下就停';
  });
  $('lockbar').hidden=!locked;
  document.body.classList.toggle('locked',locked);
}
function paintGate(){
  /* 建图中 cerberus-stack 是停的，但 mapping.launch 自带任务层，
     遥控链路仍然可用，所以这里要放行。 */
  const drive=(stackUp()||S.mapping)&&S.mqtt&&!estopLocked();
  $('dpad').classList.toggle('off',!drive);
  $('gears').classList.toggle('off',!drive);
  document.querySelectorAll('.gear').forEach(g=>{
    g.disabled=!drive;
    g.classList.toggle('on',g.dataset.gear===gear);
  });
  /* 只有手动建图才浮出摇杆和急停；自主扫时人不用插手 */
  const manualNow=!!(S.mapping&&mapManual);
  $('mdpad').hidden=!manualNow;
  $('mestop').hidden=!manualNow;
  $('mdpad').classList.toggle('off',!drive);
  /* 只有确实知道"栈没起"时才盖住摇杆；建图中栈是故意停的，别盖 */
  $('bootmask').hidden=!(S.stackKnown&&!S.stack&&!S.mapping);
  $('boottip').textContent=S.probe
    ?'语音和遥控都在整机栈里，栈没起就都不响应。'
    :'控制探针没连上，无法从这里起栈。';
  const b=$('bootBtn');
  b.disabled=!S.probe||b.dataset.busy==='1';
}

/* ---------------- 轮询 ---------------- */
async function poll(){
  const t0=performance.now();
  try{
    const r=await fetch('/api/state',{cache:'no-store'});
    const s=await r.json();
    S.rtt=Math.round(performance.now()-t0);
    S.mqtt=!!s.connected;
    S.acks=s.acks||[];
    const t=s.telemetry||{};
    S.mode=(t.mode||'').trim();
    const sen=t.sensors||{};
    S.radar=(sen.scan_min_m!=null)?Number(sen.scan_min_m):null;
    S.scanAge=(sen.scan_age_s!=null)?Number(sen.scan_age_s):null;
    const pw=t.power||{};
    S.batt=(pw.batt_v!=null)?Number(pw.batt_v):null;
    const ch=t.chassis||{};
    const flags=String(ch.flags||'').toUpperCase().split(',');
    S.estopRemote=!!t.estop||String(ch.state||'').toUpperCase()==='ESTOP'||
      flags.indexOf('ESTOP')>=0;
  }catch(e){S.mqtt=false;S.rtt=0;}
  paintBar();paintChips();paintEstop();paintGate();
  syncCam();
}
/* 画面只会整机栈里才有（相机/relay 都在栈里）。栈停着时每个 1.5s 重连一次
   完全是白花流量，而且“画面连接中…/视频断开，重连中…”来回闪，看着很烦。
   栈没起就不拉，等栈起来再自动接上。 */
function camWanted(){
  if(S.mapping)return true;
  return S.stackKnown?S.stack:S.mqtt;
}
function syncCam(){
  if(TAB!=='drive')return;
  if(!camWanted()){
    if(!camIdle){
      camIdle=true;
      stopCam();
      camTip(S.stackKnown?'整机未启动，无画面':'链路未就绪');
    }
    return;
  }
  if(camIdle){
    camIdle=false;camLast=performance.now();
    camBootAt=performance.now();
    camRun();
  }
}
async function pollModules(){
  try{
    const r=await fetch('/probe/modules',{cache:'no-store'});
    if(!r.ok)throw new Error('HTTP '+r.status);
    const j=await r.json();
    S.probe=true;S.stackKnown=true;
    S.stack=!!j.stack_active;S.mapping=!!j.mapping_running;
  }catch(e){
    if(S.probe)toast('控制探针未连接：起栈 / 系统状态不可用',4000);
    S.probe=false;S.stackKnown=false;
  }
  $('info').textContent='探针 '+(S.probe?'正常':'未连接')+
    ' · 整机 '+(S.stackKnown?(S.stack?'运行中':'已停止'):'—')+
    ' · 建图 '+(S.stackKnown?(S.mapping?'运行中':'未运行'):'—');
  paintGate();
}

/* ---------------- 遥控 ---------------- */
let teleSending=false,telePending=null;
async function tele(vx,wz){
  /* 面板会在同一条 MQTT 连接里先发 enable 再发这一帧，避免两次 HTTP
     之间隔一个往返、被车端 0.5s 看门狗判成 NEED_ENABLE。 */
  telePending={vx:vx,wz:wz,ensure:true};
  if(teleSending)return;
  teleSending=true;
  try{
    while(telePending){
      const p=telePending;telePending=null;
      try{
        await fetch('/api/teleop',{method:'POST',
          headers:{'content-type':'application/json'},body:JSON.stringify(p)});
      }catch(e){}
    }
  }finally{teleSending=false;}
}
async function teleStop(){
  await tele(0,0);
  post('/api/command',{command_type:'teleop.disable'});
}

/* ---------------- 八方向键 ---------------- */
/* 摇杆要推到位才有速度，手指稍微偏一点就是另一组速度，现场很难稳住；
   实际用得最多的还是「往前走一段 / 原地转个弯」，八方向一按即全速、松手即停。
   仍然支持按住后滑到相邻方向，不用抬手指重按。
   **后退的两个斜角符号是反的**：差速车后退 + 左打方向会让车头向左、
   车尾向右摆，现场看到的是「按左下却往右下转」。倒车时方向盘左打、
   车尾向左，才是用户要的「往左后走」，所以 bl 用 wz<0、br 用 wz>0。*/
const DVEC={f:[1,0],b:[-1,0],l:[0,1],r:[0,-1],
            fl:[1,1],fr:[1,-1],bl:[-1,-1],br:[-1,1]};
let padId=null,padDir=null,padTimer=0;

function padVel(d){
  const sp=SPEEDS[gear],m=DVEC[d];
  if(!m)return [0,0];
  /* 斜向乘 0.707：否则线速度和角速度同时给满，实际速度是直线的 1.41 倍 */
  const k=(m[0]&&m[1])?Math.SQRT1_2:1;
  return [m[0]*sp[0]*k,m[1]*sp[1]*k];
}
/* 按指针相对中心的方位取 8 个扇区之一；中心 22% 内视为没按 */
function padPick(el,x,y){
  const r=el.getBoundingClientRect();
  const dx=(x-(r.left+r.width/2))/(r.width/2);
  const dy=(y-(r.top+r.height/2))/(r.height/2);
  if(Math.hypot(dx,dy)<0.22)return null;
  /* 扇区下标 -4..4（0=右，正为上），加 4 转成数组下标。
     不能写成 {0:'r',-4:'l'} —— 负数字面量当对象键是语法错误。 */
  const idx=Math.round(Math.atan2(-dy,dx)*180/Math.PI/45);
  const T=['l','bl','b','br','r','fr','f','fl','l'];
  return T[idx+4]||null;
}
function padPaint(d){
  document.querySelectorAll('.dpad').forEach(p=>{
    p.querySelectorAll('[data-dir]').forEach(b=>{
      b.classList.toggle('on',b.dataset.dir===d);
    });
  });
}
function padSet(d){
  if(d===padDir)return;
  padDir=d;
  padPaint(d);
  if(d){
    const [v,w]=padVel(d);
    $('spd').textContent=v.toFixed(2)+' m/s · '+w.toFixed(2)+' rad/s';
    tele(v,w);
  }else{
    /* 手指滑回中心：立即发 0，但手指还按着，所以不发 disable */
    $('spd').textContent='0.00 m/s · 0.00 rad/s';
    tele(0,0);
  }
}
function padClear(){
  padDir=null;
  padPaint(null);
  if(padTimer){clearInterval(padTimer);padTimer=0;}
  $('spd').textContent='0.00 m/s · 0.00 rad/s';
}
/* 切后台 / 失焦 / 切页签时统一收手势：iOS 和 Android 都可能不再补发 pointerup */
function endPads(){
  if(padId===null)return;
  padId=null;padClear();
  teleStop();
}
function bindPad(el){
  el.addEventListener('pointerdown',e=>{
    /* 建图会停掉 cerberus-stack，但 mapping.launch 自带任务层，
       MQTT 链路仍在——所以建图中也要允许开，否则手动建图没法走。 */
    if(!(stackUp()||S.mapping)||!S.mqtt||estopLocked()){
      toast(estopLocked()?'急停锁存中':(!S.mqtt?'链路未就绪':'整机未启动'));
      return;
    }
    e.preventDefault();
    keepAwake();
    padId=e.pointerId;
    try{el.setPointerCapture(e.pointerId);}catch(x){}
    if(navigator.vibrate)navigator.vibrate(8);
    padSet(padPick(el,e.clientX,e.clientY));
    if(!padTimer)padTimer=setInterval(()=>{
      /* 车端 0.5s 看门狗：按住不动也要持续喂速度 */
      if(padDir){const [v,w]=padVel(padDir);tele(v,w);}
    },100);
  });
  el.addEventListener('pointermove',e=>{
    if(e.pointerId!==padId)return;
    padSet(padPick(el,e.clientX,e.clientY));
  });
  ['pointerup','pointercancel'].forEach(ev=>el.addEventListener(ev,e=>{
    if(e.pointerId!==padId)return;
    endPads();
  }));
  el.addEventListener('lostpointercapture',()=>{if(padId!==null)endPads();});
}
bindPad($('dpad'));
bindPad($('mdpad'));

document.querySelectorAll('.gear').forEach(g=>{
  g.classList.toggle('on',g.dataset.gear===gear);
  g.addEventListener('click',()=>{
    gear=g.dataset.gear;
    localStorage.setItem('cerb.gear',gear);
    paintGate();
    toast('速度：'+GEAR_NAME[gear],1400);
  });
});

/* ---------------- 急停 ---------------- */
let holdTimer=0;
async function doEstop(){
  await teleStop();
  S.estopLocal=true;paintEstop();paintGate();
  /* 不等回执就先把 UI 切到"已急停"（安全优先，不能卡），但车端没确认
     必须回滚——否则按钮写着"急停锁存"而车根本没收到，是最坏的一种谎。 */
  post('/api/command',{command_type:'safety.estop'}).then(async j=>{
    if(!j.ok){S.estopLocal=false;paintEstop();paintGate();return;}
    const a=await waitAck(j.msg_id,2600);
    if(!a||a.ok===false){
      S.estopLocal=false;paintEstop();paintGate();
      toast(a?(a.message||'车端拒绝急停'):
        ('急停未得到车端确认'+
         (S.stackKnown&&!S.stack?'（整机未启动，请用车上物理急停）':'')),8000);
    }
  });
  if(navigator.vibrate)navigator.vibrate([40,50,40]);
}
async function clearEstop(){
  S.estopLocal=false;
  const j=await cmd('safety.clear_estop',{},{okMsg:'已解除急停'});
  if(j.ok&&S.estopRemote){
    toast('解除命令已下发；若仍显示急停，请检查车上物理急停按钮',5000);
  }
  paintEstop();paintGate();
}
/* 驾驶页和建图页各有一个急停（手动建图时右手边不能没有急停） */
function bindEstop(el){
  el.addEventListener('pointerdown',e=>{
    e.preventDefault();
    /* 按住解除的 1 秒里手指很容易滑出圆形边缘；捕获指针后
       pointerleave 不再触发，否则稍微一动就被判成松手。 */
    try{el.setPointerCapture(e.pointerId);}catch(x){}
    if(!estopLocked()){
      if(navigator.vibrate)navigator.vibrate(18);
      doEstop();
      return;
    }
    el.classList.add('holding');
    if(navigator.vibrate)navigator.vibrate(10);
    if(holdTimer)clearTimeout(holdTimer);
    holdTimer=setTimeout(()=>{
      holdTimer=0;
      document.querySelectorAll('.estop').forEach(b=>b.classList.remove('holding'));
      clearEstop();
    },1000);
  });
  ['pointerup','pointercancel','pointerleave'].forEach(ev=>el.addEventListener(ev,()=>{
    if(holdTimer){
      clearTimeout(holdTimer);holdTimer=0;
      document.querySelectorAll('.estop').forEach(b=>b.classList.remove('holding'));
      toast('松手太快，未解除急停',1600);
    }
  }));
}
bindEstop($('estopBtn'));
bindEstop($('mestop'));

/* ---------------- 起栈 ---------------- */
$('bootBtn').addEventListener('click',bootStack);
async function bootStack(){
  const b=$('bootBtn');
  b.dataset.busy='1';b.disabled=true;b.textContent='启动中…';
  $('bootmsg').textContent='';
  const j=await post('/probe/stack/start',{});
  if(!j.ok){
    b.dataset.busy='';b.disabled=false;b.textContent='重新尝试';
    paintGate();return;
  }
  $('bootmsg').textContent=j.message||'已下发，等待节点就绪…';
  let n=0;
  const timer=setInterval(async()=>{
    n++;
    await pollModules();
    if(S.stack){
      clearInterval(timer);
      b.dataset.busy='';b.disabled=false;b.textContent='启动整机';
      toast('整机已启动',3000);
      return;
    }
    if(n>=30){
      clearInterval(timer);
      b.dataset.busy='';b.disabled=false;b.textContent='重新尝试';
      $('bootmsg').textContent='60 秒仍未就绪，用桌面版看日志';
      return;
    }
    $('bootmsg').textContent='等待节点就绪… '+(n*2)+' s';
  },2000);
}

/* ---------------- 抽屉 ---------------- */
function openSheet(){$('sheet').hidden=false;}
function closeSheet(){$('sheet').hidden=true;}
$('moreBtn').addEventListener('click',openSheet);
$('sheetX').addEventListener('click',closeSheet);
$('sheet').addEventListener('click',e=>{if(e.target===$('sheet'))closeSheet();});

document.querySelectorAll('[data-m]').forEach(b=>b.addEventListener('click',async()=>{
  const m=b.dataset.m;
  if(!stackUp()){toast('整机未启动');return;}
  if(estopLocked()&&m!=='estop'){toast('先解除急停');return;}
  const j=(m==='follow')
    ?await cmd('follow.start',{},{okMsg:'已切换：跟随'})
    :await cmd('mode.set',{mode:m},{okMsg:'已切换：'+(LABEL[m]||m)});
  if(j.ok){
    S.mode=m;paintBar();closeSheet();
  }
}));
$('goBtn').addEventListener('click',async()=>{
  const x=parseFloat($('gx').value),y=parseFloat($('gy').value);
  if(!isFinite(x)||!isFinite(y)){toast('x / y 要填数字');return;}
  // 朝向留空 -> 不传 yaw_deg，车端按行进方向推断（详见桌面版 sendGoal）
  const raw=$('gyaw').value.trim();
  const p={x:x,y:y,frame_id:'map'};
  if(raw!==''){const yaw=parseFloat(raw);if(isFinite(yaw))p.yaw_deg=yaw;}
  const j=await cmd('nav.goto_indoor',p,{okMsg:'目标已下发'});
  if(j.ok)closeSheet();
});
$('cancelBtn').addEventListener('click',()=>{cmd('nav.cancel',{},{okMsg:'已取消导航'});});
$('sayBtn').addEventListener('click',async()=>{
  const ta=$('say'),t=(ta.value||'').trim();
  if(!t)return;
  const j=await cmd('voice.say',{text:t},{noAck:true});
  if(j.ok){ta.value='';toast('已播报',2000);}
});
$('sayClear').addEventListener('click',()=>{$('say').value='';});
$('stopStackBtn').addEventListener('click',async()=>{
  if(!confirm('先急停，再停止整机栈。停止后遥控不可用，继续？'))return;
  const b=$('stopStackBtn'),old=b.textContent;
  b.disabled=true;b.textContent='正在停止…';
  /* 停止要等 systemctl 把整组停完，以前什么都不显示，用户以为没反应
     就反复点，最后栈停了反而不知道。 */
  toast('正在停止整机，等雷达/相机退出…',9000);
  cmd('safety.estop',{},{noAck:true}).catch(()=>{});
  await new Promise(r=>setTimeout(r,400));
  const j=await post('/probe/stack/stop',{});
  b.disabled=false;b.textContent=old;
  if(j.ok){toast(j.message||'整机已停止',5000);closeSheet();}
  pollModules();paintBar();
});

/* ---------------- 视频：只解最新一帧的 MJPEG ---------------- */
let camQuality=localStorage.getItem('cerb.cam')||'low';
if(camQuality!=='mid')camQuality='low';
let camGen=0,camAbort=null,camLast=performance.now();
let camDecoding=false,camPending=null,camTimer=0,camIdle=false;
/* 栈从“停”变“跑”的时刻。栈刚起时 mjpeg_relay 比相机/雷达慢十几秒，
   这段里反代一直是 502，提示要说“启动中”而不是“断了”。 */
let camBootAt=0;
function camTip(t){
  const el=$('camtip');
  if(!t){el.hidden=true;return;}
  el.hidden=false;el.textContent=t;
}
function camUrl(){
  const q=camQuality==='mid'
    ?{w:480,h:360,qq:55,f:12}
    :{w:320,h:240,qq:45,f:8};
  /* 走面板同源 /cam 反代：否则 PWA 用 https 打开时，
     http://:8090 的取流会被浏览器当混合内容拦掉。 */
  return '/cam?type=mjpeg&topic=/camera/color/image_raw&quality='+q.qq+
    '&width='+q.w+'&height='+q.h+'&fps='+q.f;
}
/* 横屏时视频要占满高度、宽度按真实比例算，两侧按钮才能贴着画面。
   用 grid 的 auto 轨道 + aspect-ratio 算不准（空间不足时列会重叠），
   所以直接量行高、按比例把宽度算好写死。 */
function layoutVideo(){
  const v=$('view'),cv=$('cam');
  if(!v)return;
  if(!matchMedia('(orientation:landscape)').matches){v.style.width='';return;}
  const hdr=document.querySelector('header').getBoundingClientRect().height||46;
  const availH=Math.max(80,v.getBoundingClientRect().height||(innerHeight-hdr));
  const ar=(cv.width&&cv.height)?(cv.width/cv.height):(4/3);
  const stickW=$('dpad').getBoundingClientRect().width||110;
  const sideW=Math.min(innerWidth*0.22,116);
  const maxW=Math.max(80,innerWidth-(stickW+20)-sideW-2);
  const w=Math.max(80,Math.min(availH*ar,maxW));
  v.style.width=Math.round(w)+'px';
}
function camDraw(b){
  camPending=b;
  if(camDecoding)return;
  camDecoding=true;
  (async()=>{
    while(camPending){
      const x=camPending;camPending=null;
      try{
        const bmp=await createImageBitmap(new Blob([x],{type:'image/jpeg'}));
        const cv=$('cam');
        const bw=bmp.width,bh=bmp.height;
        if(cv.width!==bw||cv.height!==bh){
          cv.width=bw;cv.height=bh;
        }
        cv.getContext('2d').drawImage(bmp,0,0);
        /* 首帧/画质切换后按真实宽高比重排，横屏时视频宽度靠它定 */
        if(bw>0&&bh>0&&(cv.width!==bw||cv.height!==bh||!cv.dataset.fit)){
          cv.dataset.fit='1';layoutVideo();
        }
        camLast=performance.now();camTip('');
        if(bmp.close)bmp.close();
      }catch(e){}
    }
    camDecoding=false;
  })();
}
async function camRun(){
  const gen=++camGen;
  if(camAbort){try{camAbort.abort();}catch(e){}}
  const ac=new AbortController();camAbort=ac;
  camTip('画面连接中…');
  try{
    const res=await fetch(camUrl(),{signal:ac.signal,cache:'no-store'});
    if(!res.ok)throw new Error('HTTP '+res.status);
    if(!res.body)throw new Error('no stream');
    const reader=res.body.getReader();
    let buf=new Uint8Array(0);
    while(true){
      const rd=await reader.read();
      if(rd.done)break;
      if(rd.value&&rd.value.length){
        const nb=new Uint8Array(buf.length+rd.value.length);
        nb.set(buf);nb.set(rd.value,buf.length);buf=nb;
      }
      /* 从尾部找最后一张完整 JPEG：积压的旧帧直接丢掉，延迟有上界 */
      let eoi=-1;
      for(let i=buf.length-2;i>=0;i--){
        if(buf[i]===0xFF&&buf[i+1]===0xD9){eoi=i+2;break;}
      }
      if(eoi<0){
        if(buf.length>4000000)buf=new Uint8Array(0);
        continue;
      }
      let soi=-1;
      for(let i=eoi-2;i>=1;i--){
        if(buf[i-1]===0xFF&&buf[i]===0xD8){soi=i-1;break;}
      }
      if(soi<0){buf=buf.slice(eoi);continue;}
      const jpg=buf.slice(soi,eoi);
      buf=buf.slice(eoi);
      if(buf.length>4000000)buf=new Uint8Array(0);
      camDraw(jpg);
    }
  }catch(e){
    if(e.name!=='AbortError'){
      /* 栈刚起来的 45s 内 502 是正常的（视频节点最后就绪），
         过了这段还失败才算异常，用词要区分开。 */
      const booting=performance.now()-camBootAt<45000;
      camTip(booting?'视频服务启动中…':'视频未就绪，重试中…');
    }
  }finally{
    /* 切到建图页时 stopCam 会递增 camGen，这里就不该再拉起重连，
       否则 MJPEG 会在后台一直偷流量。
       整机栈停着时同理：相机和 relay 都在栈里，重连只会白花流量。 */
    if(gen===camGen&&TAB==='drive'&&camWanted()){
      camTimer=setTimeout(camRun,1500);
    }
  }
}
function stopCam(){
  camGen++;                       // 让正在跑的循环失效，finally 不再重连
  if(camAbort){try{camAbort.abort();}catch(e){}camAbort=null;}
  if(camTimer){clearTimeout(camTimer);camTimer=0;}
  const cv=$('cam'),ctx=cv.getContext('2d');
  ctx.fillStyle='#000';ctx.fillRect(0,0,cv.width,cv.height);
}
setInterval(()=>{
  if(TAB!=='drive')return;
  if(!camWanted())return;
  if(performance.now()-camLast>6000){
    camLast=performance.now();camTip('画面无更新，重连中…');camRun();
  }
},3000);
document.querySelectorAll('[data-q]').forEach(b=>{
  b.classList.toggle('on',b.dataset.q===camQuality);
  b.addEventListener('click',()=>{
    camQuality=b.dataset.q;
    localStorage.setItem('cerb.cam',camQuality);
    document.querySelectorAll('[data-q]').forEach(x=>{
      x.classList.toggle('on',x.dataset.q===camQuality);
    });
    camRun();
    toast('画质：'+(camQuality==='low'?'流畅':'标准'),1500);
  });
});

/* ---------------- 建图页 ---------------- */
/* 页签互斥：驾驶页拉视频、建图页拉地图，绝不同时。
   视频是 MJPEG 持续推流（每帧几十 KB），走 4G 时是流量和电量的大头；
   地图一张 3.8KB、渲染 12ms（实测），便宜得多。 */
let mapMeta=null,mapBmp=null,mapRatio=null;
let mapScale=2,mapZoom=1,mapPanX=0,mapPanY=0,mapFit=1;
let mapTimer=0,mapSysTimer=0,mapBusy=false;
let lastPose=null,lastPoseAt=0,stuckFlag=false;

/* 地图原生只有 358x237（0.05m/px），细节就那么多。放大到 1.6x / 3x 以上时
   换更高 scale 重渲，否则 Retina 屏上放大后就是一团马赛克。
   实测成本：scale=2 是 35ms/7KB，scale=4 约 110ms/20KB——就算 2fps 也才
   0.2 核，比视频流便宜得多。 */
function mapScaleFor(z){return z>=3?4:(z>=1.6?3:2);}

function setTab(t){
  if(TAB===t)return;
  TAB=t;
  document.body.dataset.tab=t;
  document.querySelectorAll('#tabs button').forEach(b=>{
    b.classList.toggle('on',b.dataset.tab===t);
  });
  keepAwake();
  if(t==='map'){
    stopCam();endPads();
    mapEnter();
  }else{
    mapLeave();
    camLast=performance.now();
    camIdle=false;
    if(camWanted())camRun();
    layoutVideo();
  }
}
document.querySelectorAll('#tabs button').forEach(b=>{
  b.addEventListener('click',()=>setTab(b.dataset.tab));
});

function mapApply(){
  const cv=$('mapimg');
  if(!cv.width)return;
  const box=$('mapview').getBoundingClientRect();
  const s=mapFit*mapZoom;
  const w=cv.width*s,h=cv.height*s;
  const ox=(box.width-w)/2+mapPanX;
  const oy=(box.height-h)/2+mapPanY;
  const st=$('mapstage');
  st.style.width=cv.width+'px';
  st.style.height=cv.height+'px';
  st.style.transform='translate('+ox.toFixed(1)+'px,'+oy.toFixed(1)+'px) scale('+s.toFixed(4)+')';
}
function mapFitCalc(){
  const cv=$('mapimg');
  if(!cv.width)return;
  const box=$('mapview').getBoundingClientRect();
  /* 上面留 34px 给状态条、下面留 72px 给按钮，别让字压在图上 */
  const fw=Math.max(60,box.width-16),fh=Math.max(60,box.height-106);
  const f=Math.min(fw/cv.width,fh/cv.height);
  mapFit=(isFinite(f)&&f>0)?f:1;
}
function mapReset(){mapZoom=1;mapPanX=0;mapPanY=0;mapFitCalc();mapApply();}

function mapCoverage(){
  const cv=$('mapimg');
  if(!cv.width||!mapMeta)return;
  let known=0,total=0;
  try{
    /* willReadFrequently：每 2s 要回读一次像素，不加的话 canvas 会走
       GPU 后端，手机上每读一次都要同步一次显存，反而自掉帧。 */
    const d=cv.getContext('2d',{willReadFrequently:true})
      .getImageData(0,0,cv.width,cv.height).data;
    for(let i=0;i<d.length;i+=4){
      total++;
      /* 服务端三态：unknown=(205,205,205)、free=(250)、occupied=(30,34,44)。
         中间的 26..64 也画成灰，所以「不是 205 灰」就等于已知栅格。 */
      if(!(d[i]===205&&d[i+1]===205&&d[i+2]===205))known++;
    }
  }catch(e){return;}
  mapRatio=total?known/total:null;
}

function mapDrawRobot(){
  const ov=$('mapov');
  if(!ov.width)return;
  const ctx=ov.getContext('2d');
  ctx.clearRect(0,0,ov.width,ov.height);
  const p=mapMeta&&mapMeta.robot;
  if(!mapMeta||!mapMeta.has_map||!p)return;
  /* PNG 可能被服务端按 scale 放大过，这里按 canvas/地图 的比例换算；
     否则 scale=2 时车标会跑到左上角 1/4 处。 */
  const k=(ov.width/(mapMeta.width||ov.width))||1;
  const res=mapMeta.resolution||0.05;
  const ox=mapMeta.origin_x||0,oy=mapMeta.origin_y||0;
  const h=mapMeta.height||ov.height;
  /* 与 map_render.cpp 的 world_to_px 一致：PNG 第 0 行在顶部，y 要翻转 */
  const px=((p.x-ox)/res)*k;
  const py=((h-1)-(p.y-oy)/res)*k;
  const r=Math.max(6,0.22/res*k);
  ctx.save();
  ctx.translate(px,py);
  ctx.rotate(-p.yaw_deg*Math.PI/180);
  ctx.fillStyle='rgba(239,68,68,.95)';
  ctx.beginPath();ctx.arc(0,0,r,0,Math.PI*2);ctx.fill();
  ctx.fillStyle='#ffc83c';
  ctx.beginPath();
  ctx.moveTo(r*1.9,0);
  ctx.lineTo(-r*0.5,r*0.95);
  ctx.lineTo(-r*0.5,-r*0.95);
  ctx.closePath();ctx.fill();
  ctx.restore();
}

function mapPaint(bmp){
  const cv=$('mapimg'),ov=$('mapov');
  const resized=(cv.width!==bmp.width||cv.height!==bmp.height);
  if(resized){
    cv.width=ov.width=bmp.width;
    cv.height=ov.height=bmp.height;
  }
  cv.getContext('2d',{willReadFrequently:true}).drawImage(bmp,0,0);
  if(resized)mapFitCalc();
  mapApply();
  mapCoverage();
}

function mapStatus(){
  const m=mapMeta;
  if(!m||!m.has_map){
    $('cmSize').textContent='地图 —';
  }else{
    const res=m.resolution||0.05;
    $('cmSize').textContent=(m.width*res).toFixed(1)+' × '+(m.height*res).toFixed(1)+' m';
  }
  /* 卡住检测：建图中位姿 8 秒没动就提示，人不带屏也能知道车停住了 */
  const p=m&&m.robot;
  if(S.mapping&&p){
    const now=Date.now();
    if(!lastPose||Math.hypot(p.x-lastPose.x,p.y-lastPose.y)>0.08){
      lastPose={x:p.x,y:p.y};lastPoseAt=now;stuckFlag=false;
    }else if(now-lastPoseAt>8000){
      stuckFlag=true;
    }
  }else{
    lastPose=null;stuckFlag=false;
  }
  const scan=$('cmScan');
  if(stuckFlag){
    scan.textContent='原地未动 · 可能卡住';
    scan.className='chip warn';
  }else{
    if(!m||!m.has_map||mapRatio==null){
      scan.textContent='已知 —';
    }else{
      const res=m.resolution||0.05;
      const area=mapRatio*m.width*m.height*res*res;
      scan.textContent='已知 '+area.toFixed(1)+' m² · '+Math.round(mapRatio*100)+'%';
    }
    scan.className='chip';
  }
  $('mbManual').disabled=!S.probe||S.mapping;
  $('mbAuto').disabled=!S.probe||S.mapping;
  $('mbStop').disabled=!S.probe||!S.mapping;
  $('mbSave').disabled=!S.probe||!m||!m.has_map;
  paintExplore();
}

/* 自主探索的状态。手机屏幕上没有日志，而探索最常见的结局是
   「自己判定完成/自己放弃」，不给提示的话人只会以为车坏了或者建图卡了。
   数据来源：/probe/status 的 explore 字段（探索节点 1Hz 发布）。 */
const EXP_LABEL={
  wait_map:'等地图',stale_map:'地图超时',no_tf:'等定位',
  wait_nav:'等导航',wait_map_ready:'等地图成形',robot_off_map:'车不在地图上',
  paused_mode:'已暂停（非 waypoint）',exploring:'探索中',goal_sent:'去目标点',
  retry_wait:'等导航就绪',no_frontier:'暂无边界',finished:'探索完成'};
function paintExplore(){
  const el=$('cmExp');
  /* 建图停了就不要显示最后一帧状态，那是残留的旧值 */
  if(!S.mapping||!S.explore||!S.explore.state){el.hidden=true;return;}
  const ex=S.explore;
  el.hidden=false;
  let txt='探索：'+(EXP_LABEL[ex.state]||ex.state);
  if(ex.state==='finished')txt='探索完成 · 请保存';
  else if(ex.clusters!=null)txt+=' '+(ex.clusters|0);
  el.textContent=txt;
  /* 只有出问题时才染色，正常探索不要一直闪红；
     finished 用 warn（黄）而不是加一个不存在的 .chip.ok */
  const bad=['stale_map','no_tf','wait_nav','robot_off_map','paused_mode'];
  el.className='chip'+(ex.state==='finished'?' warn':
    (bad.indexOf(ex.state)>=0?' danger':''));
}

async function sysPoll(){
  if(TAB!=='map')return;
  try{
    const r=await fetch('/api/sys',{cache:'no-store'});
    S.sys=await r.json();
  }catch(e){S.sys=null;}
  const y=S.sys,parts=[];
  if(y&&y.mem_avail_mb!=null)parts.push('内存 '+y.mem_avail_mb+'/'+y.mem_total_mb+'M');
  if(y&&y.load1!=null)parts.push('负载 '+y.load1.toFixed(1)+(y.cores?'/'+y.cores:''));
  if(y&&y.temp_c!=null)parts.push(y.temp_c+'℃');
  const el=$('cmSys');
  el.textContent=parts.join(' · ')||'—';
  let cls='chip';
  if(y&&y.mem_avail_mb!=null&&y.mem_avail_mb<300)cls+=' danger';
  else if(y&&y.load1!=null&&y.cores&&y.load1>y.cores*0.9)cls+=' warn';
  el.className=cls;
}

async function mapPoll(){
  if(TAB!=='map'||mapBusy)return;
  mapBusy=true;
  try{
    /* 顺便取一次 /probe/status：自主探索的状态只在那个接口里，
       而 mapStatus 需要它。单独一次请求比把探针接口大改便宜。 */
    const sr=await fetch('/probe/status',{cache:'no-store'});
    if(sr.ok){
      const st=await sr.json();
      S.explore=(st&&st.explore)||null;
      S.mapping=!!(st&&st.mapping_running);
    }
    const mr=await fetch('/probe/map/meta',{cache:'no-store'});
    if(mr.ok)mapMeta=await mr.json();
    if(mapMeta&&mapMeta.has_map&&mapMeta.width>0){
      /* scale 跟着缩放级别走（见 mapScaleFor）：看全景时 2 就够，
         双指放大看细节时再拉 3/4，不放大就不多花 CPU。 */
      mapScale=mapScaleFor(mapZoom);
      const resp=await fetch('/probe/map.png?scale='+mapScale+'&robot=0&t='+Date.now(),
        {cache:'no-store'});
      if(!resp.ok)throw new Error('HTTP '+resp.status);
      const bmp=await createImageBitmap(await resp.blob());
      const old=mapBmp;mapBmp=bmp;
      mapPaint(bmp);
      if(old&&old.close)old.close();
      $('maptip').hidden=true;
    }else{
      $('maptip').hidden=false;
      $('maptip').textContent='暂无地图';
    }
    mapDrawRobot();
    mapStatus();
  }catch(e){
    $('maptip').hidden=false;
    $('maptip').textContent='探针未连接';
    mapStatus();
  }finally{mapBusy=false;}
}

function mapEnter(){
  mapReset();
  mapPoll();sysPoll();
  if(!mapTimer)mapTimer=setInterval(mapPoll,2000);
  if(!mapSysTimer)mapSysTimer=setInterval(sysPoll,5000);
}
function mapLeave(){
  if(mapTimer){clearInterval(mapTimer);mapTimer=0;}
  if(mapSysTimer){clearInterval(mapSysTimer);mapSysTimer=0;}
}

/* ---- 手势：单指平移、双指缩放、双击复位 ---- */
const mv=$('mapview');
let mptrs=new Map(),mBase=null,lastTapAt=0;
mv.addEventListener('pointerdown',e=>{
  if(e.target.closest('#mapbar'))return;
  e.preventDefault();
  mptrs.set(e.pointerId,{x:e.clientX,y:e.clientY});
  try{mv.setPointerCapture(e.pointerId);}catch(x){}
  if(mptrs.size===1){
    mBase={mode:'pan',x:e.clientX,y:e.clientY,px:mapPanX,py:mapPanY};
  }else if(mptrs.size===2){
    const a=[...mptrs.values()];
    mBase={mode:'zoom',d:Math.hypot(a[0].x-a[1].x,a[0].y-a[1].y),
      z:mapZoom,cx:(a[0].x+a[1].x)/2,cy:(a[0].y+a[1].y)/2,
      px:mapPanX,py:mapPanY};
  }
});
mv.addEventListener('pointermove',e=>{
  if(!mptrs.has(e.pointerId)||!mBase)return;
  mptrs.set(e.pointerId,{x:e.clientX,y:e.clientY});
  const box=mv.getBoundingClientRect();
  if(mptrs.size===1&&mBase.mode==='pan'){
    mapPanX=mBase.px+(e.clientX-mBase.x);
    mapPanY=mBase.py+(e.clientY-mBase.y);
    mapApply();
  }else if(mptrs.size===2&&mBase.mode==='zoom'){
    const a=[...mptrs.values()];
    const d=Math.hypot(a[0].x-a[1].x,a[0].y-a[1].y);
    if(!mBase.d||!d)return;
    const nz=Math.max(0.6,Math.min(8,mBase.z*(d/mBase.d)));
    const k=nz/mBase.z;
    /* 以捏合中心为锚点：缩放前后手指下的那个地图点保持不动 */
    const mx=mBase.cx-box.left-box.width/2;
    const my=mBase.cy-box.top-box.height/2;
    mapZoom=nz;
    mapPanX=mx-(mx-mBase.px)*k;
    mapPanY=my-(my-mBase.py)*k;
    mapApply();
  }
});
['pointerup','pointercancel'].forEach(ev=>mv.addEventListener(ev,e=>{
  const st=mBase;
  mptrs.delete(e.pointerId);
  if(mptrs.size===0){
    mBase=null;
    /* 只有几乎没动的单击才算双击复位的一半；拖动或缩放后抬手不算 */
    const moved=!(st&&st.mode==='pan'&&e.clientX!==undefined)
      ||Math.hypot((e.clientX||0)-st.x,(e.clientY||0)-st.y)>10;
    const now=Date.now();
    if(!moved&&now-lastTapAt<320){mapReset();lastTapAt=0;}
    else lastTapAt=moved?0:now;
    /* 缩放级别跨阈值就重拉一张更清晰的，不等下一次 2s 轮询 */
    const want=mapScaleFor(mapZoom);
    if(want!==mapScale){mapScale=want;mapPoll();}
  }else if(mptrs.size===1){
    const a=[...mptrs.values()][0];
    mBase={mode:'pan',x:a.x,y:a.y,px:mapPanX,py:mapPanY};
  }
}));
$('mbFit').addEventListener('click',mapReset);
window.addEventListener('resize',()=>{
  if(TAB==='map'){mapFitCalc();mapApply();}
  else layoutVideo();
});

/* ---- 建图控制 ---- */
async function startMapping(explore){
  const tip=explore
    ?'自主扫：先停整机栈，再拉起 slam_toolbox 按未探索边界自己开。确认场地无障碍、急停在手？'
    :'手动扫：先停整机栈，再拉起 slam_toolbox。之后用左下角摇杆开，右下角是急停。确认？';
  if(!confirm(tip))return;
  const j=await post('/probe/mapping/start',{
    backend:'slam_toolbox',use_task:true,
    task_mode:explore?'waypoint':'teleop',
    explore:explore,restore_stack:true});
  if(j.ok){
    mapManual=!explore;
    localStorage.setItem('cerb.mm',mapManual?'1':'0');
  }
  toast(j.message||(j.ok?(explore?'已开始自主建图':'已开始手动建图'):'启动失败'),6000);
  pollModules();mapPoll();
}
$('mbManual').addEventListener('click',()=>startMapping(false));
$('mbAuto').addEventListener('click',()=>startMapping(true));
$('mbStop').addEventListener('click',async()=>{
  if(!confirm('停止建图？会按设置恢复整机栈。'))return;
  const j=await post('/probe/mapping/stop',{restore_stack:true});
  toast(j.message||(j.ok?'已停止':'停止失败'),6000);
  pollModules();mapPoll();
});
$('mbSave').addEventListener('click',async()=>{
  const d=new Date(),p2=n=>String(n).padStart(2,'0');
  const def='room_'+p2(d.getMonth()+1)+p2(d.getDate())+'_'+p2(d.getHours())+p2(d.getMinutes());
  const n=(prompt('地图名字',def)||'').trim();
  if(!n)return;
  const j=await post('/probe/map/save',{name:n});
  toast(j.message||(j.ok?'已保存':'保存失败'),6000);
});

/* ---------------- 全屏 / 常亮 / 失焦保护 ---------------- */
$('fsBtn').addEventListener('click',()=>{
  const el=document.documentElement;
  if(document.fullscreenElement){
    if(document.exitFullscreen)document.exitFullscreen();
  }else if(el.requestFullscreen){
    el.requestFullscreen().catch(()=>{});
  }
});
if(!document.documentElement.requestFullscreen)$('fsBtn').hidden=true;

let wake=null;
async function keepAwake(){
  try{
    if(!('wakeLock' in navigator)||document.hidden||wake)return;
    wake=await navigator.wakeLock.request('screen');
    wake.addEventListener('release',()=>{wake=null;});
  }catch(e){}
}
document.addEventListener('visibilitychange',()=>{
  /* 切后台必须松手：iOS/Android 都可能不再补发 pointerup */
  if(document.hidden){endPads();}
  else{
    keepAwake();poll();pollModules();
    /* 回前台补一帧地图：后台时定时器会被节流，回来别让图停在旧状态 */
    if(TAB==='map')mapPoll();
  }
});
window.addEventListener('blur',()=>{endPads();});
window.addEventListener('pagehide',()=>{tele(0,0);});
document.addEventListener('contextmenu',e=>e.preventDefault());
document.addEventListener('gesturestart',e=>e.preventDefault());

if('serviceWorker' in navigator&&location.protocol==='https:'){
  navigator.serviceWorker.register('/m/sw.js',{scope:'/m'}).catch(()=>{});
}

/* ---------------- 启动 ---------------- */
paintBar();paintChips();paintEstop();paintGate();
layoutVideo();
poll();pollModules();
/* 先探一次模块状态再决定要不要拉视频：栈停着时 camRun 只会白花流量，
   还会把“画面连接中…”闪个不停。poll() 里的 syncCam() 会在栈起来后自动接上。 */
setTimeout(()=>{if(camWanted())camRun();},400);
setInterval(poll,500);
setInterval(pollModules,3000);
</script></body></html>
"""


MANIFEST = """{
 "id": "/m",
 "name": "Cerberus 遥控",
 "short_name": "Cerberus",
 "description": "单屏遥控：视频、摇杆、急停、起栈",
 "start_url": "/m",
 "scope": "/",
 "display": "standalone",
 "orientation": "any",
 "background_color": "#0a0c11",
 "theme_color": "#0a0c11",
 "icons": [
  {"src": "/m/icon.svg", "sizes": "any", "type": "image/svg+xml",
   "purpose": "any maskable"}
 ]
}
"""

# Service Worker 只缓存页面外壳，接口一律走网络；离线打开时至少能看到
# "离线"而不是浏览器错误页。HTTPS 下才注册（见页面里的判断）。
SW_JS = """const CACHE = 'cerberus-m-1';
self.addEventListener('install', () => self.skipWaiting());
self.addEventListener('activate', (e) => e.waitUntil(self.clients.claim()));
self.addEventListener('fetch', (e) => {
  const url = new URL(e.request.url);
  if (e.request.method !== 'GET') return;
  if (url.pathname.startsWith('/api/') || url.pathname.startsWith('/probe')) return;
  const shell = ['/m', '/m.webmanifest', '/m/icon.svg'];
  if (shell.indexOf(url.pathname) < 0) return;
  e.respondWith(
    fetch(e.request)
      .then((r) => {
        const copy = r.clone();
        caches.open(CACHE).then((c) => c.put(e.request, copy));
        return r;
      })
      .catch(() => caches.match(e.request))
  );
});
"""

ICON_SVG = """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 192 192">
<rect width="192" height="192" rx="42" fill="#0a0c11"/>
<circle cx="96" cy="100" r="54" fill="none" stroke="#4c8dff" stroke-width="7"/>
<path d="M121 82a26 26 0 1 0 0 36" fill="none" stroke="#e6e9ef"
 stroke-width="12" stroke-linecap="round"/>
<circle cx="147" cy="50" r="13" fill="#3fb950"/>
</svg>
"""


class Handler(BaseHTTPRequestHandler):
    bridge = None
    probe_base = 'http://127.0.0.1:8095'
    # 【必须】默认是 HTTP/1.0，每个响应后关连接。浏览器每 500ms 轮询一次，
    # 每次都要重开 TCP；实测这条链路上新建连接要 ~1s（SYN 重传），
    # 于是页面每帧 2~3s，看起来像"网页死了"，遥控命令也赶不上 0.5s 看门狗。
    # 改 1.1 + Content-Length（_send 已带）就能复用连接，退回几十毫秒。
    protocol_version = 'HTTP/1.1'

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
        """同源反代 MJPEG：面板 /cam -> 本机 cam_server:8090/stream。

        手机用 `tailscale serve` 走 HTTPS 装 PWA 时，https 页面直接 fetch
        http://…:8090 会被浏览器当混合内容拦掉（表现就是永远黑屏）。
        经面板反代后 http / https、局域网 / 4G 都只有一个端口。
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
            # 这些都是正常断流，不是错误。原来只抓前两个，IncompleteRead 会带着
            # traceback 打到 panel.log，日志里刷了 18 次，且线程是直接崩掉的。
            pass
        finally:
            try:
                upstream.close()
            except Exception:           # noqa: BLE001
                pass

    def _send(self, code, body, ctype='application/json'):
        data = body.encode('utf-8') if isinstance(body, str) else body
        self.send_response(code)
        self.send_header('Content-Type', ctype + '; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):                        # noqa: N802 - BaseHTTPRequestHandler 约定
        if not self._check_auth():
            return
        if self.path in ('/', '/index.html'):
            self._send(200, PAGE, 'text/html')
        elif self.path in ('/m', '/m/', '/m/index.html'):
            self._send(200, MOBILE_PAGE, 'text/html')
        elif self.path in ('/m.webmanifest', '/m/manifest.webmanifest'):
            self._send(200, MANIFEST, 'application/manifest+json')
        elif self.path == '/m/sw.js':
            self._send(200, SW_JS, 'application/javascript')
        elif self.path == '/m/icon.svg':
            self._send(200, ICON_SVG, 'image/svg+xml')
        elif self.path.startswith('/cam'):
            self._proxy_video()
        elif self.path.startswith('/api/state'):
            with STATE_LOCK:
                snapshot = json.loads(json.dumps(STATE, default=str))
            # 位姿由面板侧代取（见 probe_pose 注释），取不到就是 None
            snapshot['pose'] = probe_pose(self.probe_base)
            self._send(200, json.dumps(snapshot))
        elif self.path.startswith('/api/sys'):
            self._send(200, json.dumps(sys_snapshot()))
        elif self.path.startswith('/probe'):
            self._proxy('GET')
        else:
            self._send(404, '{"ok":false,"message":"not found"}')

    def do_POST(self):                       # noqa: N802
        if not self._check_auth():
            return
        length = int(self.headers.get('Content-Length') or 0)
        raw = self.rfile.read(length) if length else b'{}'
        if self.path.startswith('/probe'):
            self._proxy('POST', raw)
            return
        try:
            body = json.loads(raw or b'{}')
        except ValueError:
            self._send(400, '{"ok":false,"message":"bad json"}')
            return

        msg_id = ''
        if self.path == '/api/teleop':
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
        elif self.path == '/api/command':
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
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if Handler.bridge.client is not None:
            Handler.bridge.client.loop_stop()


if __name__ == '__main__':
    main()
