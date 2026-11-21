#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Cerberus 网页控制面板（单文件，只依赖 paho-mqtt）。

为什么不用 Flask / rosbridge
----------------------------
车上已经有 remote_bridge 把 MQTT 命令翻译成 ROS 服务/动作，所以网页只需要
一个 MQTT 客户端 + 一个静态页。多引一个 Web 框架、多开一个 rosbridge 端口，
在 3 核板子上都是纯负担；标准库 http.server 足够支撑一个人点按钮。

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

安全
----
* 默认只监听 127.0.0.1；要给局域网访问必须显式 --host 0.0.0.0。
* 不做鉴权。放到公网前必须自己加反向代理 + 认证，或者干脆只挂 Tailscale。
* 急停按钮发的是 safety.estop（会调 /chassis/estop 锁存），不是"发 0 速度"。
"""

import argparse
import json
import os
import threading
import time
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
            return False, '未连接 broker'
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
        return info.rc == 0, ''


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
 main{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:16px;padding:18px;
  max-width:1400px;margin:0 auto}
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
 .camrow{display:flex;gap:8px;margin-top:8px}
 .camrow input{flex:1;padding:8px;border-radius:8px;border:1px solid #2d3446;background:#11151d;color:var(--fg);font:12px/1 ui-monospace,monospace}
 .camrow button{width:auto;margin:0;padding:8px 12px;font-size:13px}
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
</style></head><body>
<header><div id="dot" class="bad"></div><b>Cerberus</b><span id="conn" class="badge">连接中…</span>
<span style="flex:1"></span><span id="mode" class="badge">模式 —</span></header>
<main>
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
   <input id="gyaw" value="0" placeholder="朝向 (度)">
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
 <section class="card"><h2>安全</h2>
  <button class="stop" onclick="cmd('safety.estop')">急停</button>
  <button onclick="cmd('safety.clear_estop')">解除急停</button>
  <pre id="err"></pre>
 </section>
 <section class="card"><h2>视频</h2>
  <img class="cam" id="cam" alt="视频流未连接" src="">
  <div class="camrow">
   <input id="camurl" value="">
   <button onclick="setCam()">重连</button>
  </div>
  <pre>视频源：车的 web_video_server（整机栈已起，端口 8090）。
默认抓 /camera/color/image_raw，可用下方输入框换话题。</pre>
 </section>
 <section class="card"><h2>状态</h2><div class="kv" id="tele"></div></section>
 <section class="card"><h2>回执 / 事件</h2><pre id="log"></pre></section>
</main>
<script>
let teleopOn=false, timer=null;
// 当前按下的动作集合：支持 W+D 这类“边走边转”，
// 用 Set 而不是单个 active，否则同时按两个键会互相抵消。
const held=new Set();
let V=0.18, W=0.8;   // 人工控制速度，由滑块实时改写
async function cmd(t,p){await post('/api/command',{command_type:t,payload:p||{}});}
async function post(url,body){const r=await fetch(url,{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify(body)});const j=await r.json().catch(()=>({}));if(!j.ok){document.getElementById('err').textContent=j.message||'发送失败';}}
async function sendGoal(){
  const x=parseFloat(document.getElementById('gx').value);
  const y=parseFloat(document.getElementById('gy').value);
  const yaw=parseFloat(document.getElementById('gyaw').value||'0');
  if(!isFinite(x)||!isFinite(y)){document.getElementById('err').textContent='x/y 必须是数字';return;}
  await cmd('nav.goto_indoor',{x,y,yaw_deg:yaw,frame_id:'map'});
}
async function tele(vx,wz){
  if(!teleopOn){await post('/api/command',{command_type:'teleop.enable',payload:{}});teleopOn=true;}
  await post('/api/teleop',{vx,wz});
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
  tele(0,0);
  if(disable&&teleopOn){post('/api/command',{command_type:'teleop.disable',payload:{}});teleopOn=false;}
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

let tickCount=0;
function tick(){
  // 每 1s 重发一次 enable：车端 teleop_timeout 只有 0.5s，网络抖动会把它
  // 自动停掉，而本地 teleopOn 还是 true，之后的按键会全被拒（NEED_ENABLE）。
  if(tickCount++ % 10 === 0 && teleopOn){post('/api/command',{command_type:'teleop.enable',payload:{}});}
  // 空格优先：按下就是停，不与 W/A/D 叠加
  const vx = held.has('s') ? 0 : (held.has('f')?V:0) + (held.has('b')?-V*0.5:0);
  const wz = held.has('s') ? 0 : (held.has('l')?W:0) + (held.has('r')?-W:0);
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
document.addEventListener('visibilitychange',()=>{ if(document.hidden) stopTimer(); });
window.addEventListener('blur',()=>stopTimer());
// 视频默认降分辨率 + 限帧：web_video_server 按全尺寸 640x480@30 软编码要吃
// ~50% CPU（板子 8 核但 load 20+），降到 480x360@12 后画面延迟明显下降、
// 编码开销减半。需要看清细节时手动改回 640 或调高质量。
const camDefault=`http://${location.hostname}:8090/stream?topic=/camera/color/image_raw&type=mjpeg&quality=55&width=480&height=360&fps=12`;
function setCam(){
  const el=document.getElementById('camurl');
  const u=(el.value||camDefault).trim();
  el.value=u;
  document.getElementById('cam').src=u+(u.includes('?')?'&':'?')+'t='+Date.now();
}
document.getElementById('camurl').value=camDefault;
document.getElementById('cam').src=camDefault;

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
    if(m==='follow') cmd('follow.start');
    else cmd('mode.set',{mode:m});
    paintModes(m);   // 先本地高亮，下一次 poll 用真实模式校正
  });
});
let last='';
async function poll(){
  try{
    const r=await fetch('/api/state'); const s=await r.json();
    const dot=document.getElementById('dot');
    dot.className=s.connected?'ok':'bad';
    document.getElementById('conn').textContent=s.connected?'已连接':'未连接';
    const t=s.telemetry||{};
    paintModes(t.mode||'');
    document.getElementById('tele').innerHTML=Object.entries({模式:MODE_LABEL[t.mode]||t.mode,急停:t.estop?'锁存':'解除',接管:t.teleop?'是':'否',MQTT:t.mqtt_connected?'在线':'离线',
      电压:t.power&&t.power.batt_v,电量:t.power&&t.power.batt_pct,
      雷达:t.sensors&&t.sensors.scan_hz,最近障碍:t.sensors&&t.sensors.scan_min_m,雷达点数:t.sensors&&t.sensors.scan_points,
      X:t.pose&&t.pose.x,Y:t.pose&&t.pose.y,朝向:t.pose&&t.pose.yaw,
      网络:t.net&&t.net.iface,IP:t.net&&t.net.ip,
      负载:t.cpu&&t.cpu.load1,内存:t.mem&&t.mem.used_pct}).map(([k,v])=>`<b>${k}</b><span>${v==null?'—':v}</span>`).join('');
    document.getElementById('err').textContent=s.last_error||'';
    const log=[...(s.events||[]).map(e=>'event '+JSON.stringify(e)),...(s.acks||[]).map(a=>'ack '+JSON.stringify(a))].join('\\n');
    if(log!==last){last=log;document.getElementById('log').textContent=log;}
    // 车端看门狗（teleop_timeout）把接管停掉后，本地 teleopOn 会失步；
    // 看到 NEED_ENABLE 就复位，下一次方向键会重新发 enable。
    if((s.acks||[]).some(a=>a&&a.code==='NEED_ENABLE')){teleopOn=false;}
  }catch(e){document.getElementById('conn').textContent='面板断开';}
}
setInterval(poll,500); poll();
</script></body></html>
"""


class Handler(BaseHTTPRequestHandler):
    bridge = None

    def log_message(self, fmt, *args):      # 静音默认访问日志
        return

    def _send(self, code, body, ctype='application/json'):
        data = body.encode('utf-8') if isinstance(body, str) else body
        self.send_response(code)
        self.send_header('Content-Type', ctype + '; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):                        # noqa: N802 - BaseHTTPRequestHandler 约定
        if self.path in ('/', '/index.html'):
            self._send(200, PAGE, 'text/html')
        elif self.path.startswith('/api/state'):
            with STATE_LOCK:
                snapshot = json.loads(json.dumps(STATE, default=str))
            self._send(200, json.dumps(snapshot))
        else:
            self._send(404, '{"ok":false,"message":"not found"}')

    def do_POST(self):                       # noqa: N802
        length = int(self.headers.get('Content-Length') or 0)
        try:
            body = json.loads(self.rfile.read(length) or b'{}')
        except ValueError:
            self._send(400, '{"ok":false,"message":"bad json"}')
            return

        if self.path == '/api/teleop':
            vx = float(body.get('vx', 0.0))
            wz = float(body.get('wz', 0.0))
            ok, msg = self.bridge.send(
                'teleop.cmd', {'vx': vx, 'wz': wz}, ttl_ms=1500)
        elif self.path == '/api/command':
            ctype = str(body.get('command_type', '')).strip()
            if not ctype:
                self._send(400, '{"ok":false,"message":"缺少 command_type"}')
                return
            ok, msg = self.bridge.send(ctype, body.get('payload') or {})
        else:
            self._send(404, '{"ok":false,"message":"not found"}')
            return

        self._send(200 if ok else 503,
                   json.dumps({'ok': ok, 'message': msg}))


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
    args = parser.parse_args()

    Handler.bridge = Bridge(args.broker, args.broker_port, args.device,
                            args.prefix, args.username, args.password,
                            args.client_id)
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f'面板已启动：http://{args.host}:{args.port}  '
          f'(broker {args.broker}:{args.broker_port}, device {args.device})')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if Handler.bridge.client is not None:
            Handler.bridge.client.loop_stop()


if __name__ == '__main__':
    main()
