#!/usr/bin/env python3
"""仿真演示控制台：本地网页按钮遥控 + 状态/摄像头/地图/语音/导航可视化。

用法（仿真已启动后）：
  source /opt/ros/humble/setup.bash
  source build/native/install/setup.bash
  source build/sim/install/setup.bash
  export ROS_DOMAIN_ID=0
  /usr/bin/python3 sim/scripts/sim_console.py
然后浏览器打开 http://127.0.0.1:8765/

只依赖标准库 + rclpy，不改任何 src 包、不需要 paho/rosbridge。
"""
import argparse
import json
import math
import threading
import time
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from std_srvs.srv import SetBool
from nav2_msgs.action import NavigateToPose
from cerberus_msgs.srv import SetMode

# 本机调用不走系统 HTTP 代理（避免 http_proxy 把 127.0.0.1 请求截走）
_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))

PAGE = r"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Cerberus 仿真演示控制台</title>
<style>
:root{--bg:#0b1220;--card:#151f33;--card2:#1b2942;--line:#2b3b57;--txt:#e6edf7;--muted:#8fa3bf;--blue:#3b82f6;--teal:#14b8a6;--red:#ef4444;--green:#22c55e;--amber:#f59e0b}
*{box-sizing:border-box}
body{margin:0;font-family:system-ui,"Microsoft YaHei",sans-serif;background:var(--bg);color:var(--txt)}
header{position:sticky;top:0;z-index:20;background:rgba(15,23,42,.96);backdrop-filter:blur(6px);border-bottom:1px solid var(--line);padding:10px 16px;display:flex;gap:14px;flex-wrap:wrap;align-items:center}
header .title{font-weight:700;font-size:17px;margin-right:4px}
.chip{font-size:12px;color:var(--muted);background:var(--card);border:1px solid var(--line);border-radius:999px;padding:5px 11px;white-space:nowrap}
.chip b{color:var(--txt);font-size:13px}
.chip.warn b{color:var(--red)} .chip.ok b{color:var(--green)} .chip.run b{color:var(--amber)}
main{display:grid;grid-template-columns:minmax(340px,1.05fr) minmax(320px,.95fr);gap:14px;padding:14px;max-width:1500px;margin:0 auto}
@media(max-width:920px){main{grid-template-columns:1fr}}
.col{display:flex;flex-direction:column;gap:14px}
.card{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:14px}
.card h2{margin:0 0 4px;font-size:15px;display:flex;align-items:center;gap:6px}
.card .hint{font-size:12px;color:var(--muted);margin:0 0 10px;line-height:1.5}
.guide{background:linear-gradient(135deg,#172554,#0f2e33);border:1px solid #2b4a6b}
.guide ol{margin:6px 0 0;padding-left:20px;font-size:13px;line-height:1.8;color:#cfe0f5}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;max-width:380px;margin:0 auto}
button{border:0;border-radius:12px;padding:15px 10px;font-size:16px;font-weight:700;color:#fff;background:#334155;cursor:pointer;user-select:none;-webkit-user-select:none;touch-action:none;transition:transform .05s,filter .15s;font-family:inherit}
button:hover{filter:brightness(1.12)} button:active{transform:scale(.97)}
.dir{min-height:64px;font-size:17px}
.fwd,.back{background:var(--blue)} .left,.right{background:var(--teal)}
.stop{background:#64748b} .estop{background:var(--red)} .clear{background:var(--green)}
.soft{background:#3b4d69;font-size:13px;padding:11px 10px}
.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin-top:10px}
.row button{flex:1;min-width:88px}
.modes button{font-size:13px;padding:10px 6px;background:#2d3d59;line-height:1.35}
.modes button small{display:block;font-size:10px;font-weight:400;color:#aab8cc;margin-top:2px}
.modes button.active{background:var(--blue);box-shadow:0 0 0 2px #93c5fd}
.speed{display:flex;align-items:center;gap:10px;font-size:13px;color:var(--muted);margin-top:10px}
.speed input{flex:1;accent-color:var(--blue)}
input[type=text],input[type=number]{padding:11px 12px;border-radius:10px;border:1px solid var(--line);background:var(--bg);color:var(--txt);font-size:14px;font-family:inherit}
input[type=text]{flex:1;min-width:150px}
.chat{display:flex;flex-direction:column;gap:6px;margin-top:10px;max-height:190px;overflow-y:auto}
.msg{max-width:85%;padding:8px 11px;border-radius:12px;font-size:13px;line-height:1.45;word-break:break-word}
.msg.user{align-self:flex-end;background:#1d4ed8;color:#fff}
.msg.bot{align-self:flex-start;background:var(--card2);border:1px solid var(--line);color:#b8f3ea}
.msg.empty{align-self:center;background:transparent;color:var(--muted);border:0}
img{width:100%;border-radius:10px;background:#000;display:block;border:1px solid var(--line)}
.health{display:flex;gap:8px;flex-wrap:wrap;margin-top:8px;font-size:12px}
.dot{display:inline-flex;align-items:center;gap:5px;color:var(--muted)}
.dot i{width:8px;height:8px;border-radius:50%;background:#64748b;display:inline-block}
.dot.ok i{background:var(--green)} .dot.bad i{background:var(--red)}
.fab{position:fixed;right:18px;bottom:18px;z-index:50;width:96px;height:96px;border-radius:50%;font-size:17px;background:var(--red);box-shadow:0 8px 26px rgba(239,68,68,.45);border:4px solid rgba(255,255,255,.18)}
.fab.latched{animation:blink 1s infinite}
@keyframes blink{50%{filter:brightness(.65)}}
.navbox{display:flex;gap:8px;flex-wrap:wrap;align-items:center}
.navbox input{width:82px}
.toast{position:fixed;left:50%;bottom:24px;transform:translateX(-50%);background:#0f172a;border:1px solid var(--line);padding:9px 16px;border-radius:999px;font-size:13px;color:#cfe0f5;z-index:60;opacity:0;transition:opacity .2s;pointer-events:none}
.toast.show{opacity:1}
.small{font-size:12px;color:var(--muted)}
</style></head><body>
<header>
  <div class="title">🤖 Cerberus 仿真控制台</div>
  <div class="chip">模式 <b id="mode">-</b></div>
  <div class="chip">位置 <b>x <span id="px">0.00</span> y <span id="py">0.00</span></b></div>
  <div class="chip">朝向 <b id="yaw">0°</b></div>
  <div class="chip">速度 <b id="v">0.00</b> m/s</div>
  <div class="chip" id="estopChip">急停 <b id="estopTxt">未触发</b></div>
  <div class="chip" id="navChip" style="display:none">导航 <b id="navTxt">-</b></div>
</header>
<main>
  <div class="col">
    <div class="card guide">
      <h2>👋 新手三步</h2>
      <ol>
        <li><b>开车：</b>按住下面的方向按钮（或键盘方向键 / WASD），松开即停；点“停”立刻停。</li>
        <li><b>看效果：</b>看左边的 Gazebo 窗口，或右侧摄像头画面和 SLAM 地图。</li>
        <li><b>玩功能：</b>切模式、发语音指令、点“导航到目标点”，或随时按右下角红色急停。</li>
      </ol>
    </div>
    <div class="card">
      <h2>🎮 方向控制</h2>
      <p class="hint">按住方向键移动（自动切到“遥控 teleop”模式），松开即停。</p>
      <div class="pad">
        <div></div>
        <button class="dir fwd" data-dir="forward">▲ 前进</button>
        <div></div>
        <button class="dir left" data-dir="left">◀ 左转</button>
        <button class="dir stop" id="btnStop">■ 停</button>
        <button class="dir right" data-dir="right">▶ 右转</button>
        <div></div>
        <button class="dir back" data-dir="back">▼ 后退</button>
        <div></div>
      </div>
      <div class="speed">
        <span>慢</span>
        <input type="range" id="speed" min="0.5" max="1.5" step="0.1" value="1">
        <span>快</span>
        <button class="soft" style="flex:none;min-width:0;padding:8px 12px" id="btnTour">▶ 自动走一圈</button>
      </div>
    </div>
    <div class="card">
      <h2>🔀 模式与安全</h2>
      <p class="hint">一般开车用“遥控”，平时“待机”。</p>
      <div class="row modes" id="modeBtns">
        <button data-mode="idle">待机<small>原地不动</small></button>
        <button data-mode="teleop">遥控<small>听按钮/键盘</small></button>
        <button data-mode="follow">跟随<small>跟着人走</small></button>
        <button data-mode="waypoint">航点<small>听导航目标</small></button>
      </div>
      <div class="row">
        <button class="estop" onclick="doEstop(true)">🛑 触发急停</button>
        <button class="clear" onclick="doEstop(false)">✅ 解除急停</button>
      </div>
    </div>
    <div class="card">
      <h2>🧭 导航到目标点</h2>
      <p class="hint">需要等 Nav2 启动完成（启动后约 40 秒）；目标坐标相对地图原点，单位米。</p>
      <div class="navbox">
        <span class="small">x</span><input type="number" id="navX" value="1.2" step="0.1">
        <span class="small">y</span><input type="number" id="navY" value="0.0" step="0.1">
        <button class="soft" style="flex:none;padding:10px 14px" onclick="goNav()">🚩 出发</button>
        <button class="soft" style="flex:none;padding:10px 14px" onclick="goNav(1.2,0)">前方 1.2m</button>
        <button class="soft" style="flex:none;padding:10px 14px" onclick="goNav(0,-1.5)">右侧 -1.5m</button>
      </div>
    </div>
    <div class="card">
      <h2>💬 语音 / 云端（文字模拟说话）</h2>
      <p class="hint">发一句话，真实 cloud_gateway 调本地 mock 云端后回话。</p>
      <div class="row" style="margin-top:0">
        <input type="text" id="voice" placeholder="输入一句话，比如：洗手间在哪" onkeydown="if(event.key==='Enter')say()">
        <button class="fwd" style="flex:none;padding:11px 18px" onclick="say()">发送</button>
      </div>
      <div class="row">
        <button class="soft" onclick="say('进入跟随')">进入跟随</button>
        <button class="soft" onclick="say('停下')">停下</button>
        <button class="soft" onclick="say('触发回退')">触发回退</button>
        <button class="soft" onclick="say('洗手间在哪')">洗手间在哪</button>
      </div>
      <div class="chat" id="chat"><div class="msg empty">还没有对话</div></div>
    </div>
  </div>
  <div class="col">
    <div class="card">
      <h2>📷 摄像头画面</h2>
      <img id="cam" alt="摄像头画面">
    </div>
    <div class="card">
      <h2>🗺️ SLAM 地图</h2>
      <img id="map" alt="SLAM 地图">
    </div>
    <div class="card">
      <h2>🩺 服务状态</h2>
      <div class="health">
        <span class="dot" id="hVideo"><i></i>视频 8090</span>
        <span class="dot" id="hProbe"><i></i>探针 8095</span>
        <span class="dot" id="hCloud"><i></i>mock 云端 8300</span>
      </div>
      <p class="small" id="last" style="margin:10px 0 0">最近操作：-</p>
    </div>
  </div>
</main>
<button class="fab" id="fab" onclick="doEstop(true)">🛑<br>急停</button>
<div class="toast" id="toast"></div>
<script>
const MODE_CN={idle:'待机 idle',teleop:'遥控 teleop',follow:'跟随 follow',waypoint:'航点 waypoint'};
let driving=null, heldKeys=new Set(), estopLatched=false, lastChat='';
const $=id=>document.getElementById(id);
function toast(t){const el=$('toast');el.textContent=t;el.classList.add('show');clearTimeout(el._t);el._t=setTimeout(()=>el.classList.remove('show'),1600)}
async function post(u){try{const r=await fetch(u,{method:'POST'});const j=await r.json();if(!j.ok)toast(j.message||'操作失败');return j}catch(e){toast('请求失败：'+e)}}
function setLast(s){$('last').textContent='最近操作：'+s}
function speed(){return parseFloat($('speed').value||'1')}
async function startDrive(dir){if(driving===dir)return;driving=dir;const j=await post('/api/drive_start?dir='+dir+'&speed='+speed());if(j&&j.ok)setLast(j.message);if(driving!==dir){await post('/api/stop')}}
async function stopDrive(){if(driving===null)return;driving=null;await post('/api/stop');setLast('已停止')}
document.querySelectorAll('button[data-dir]').forEach(b=>{
  const d=b.dataset.dir;
  b.addEventListener('pointerdown',e=>{e.preventDefault();startDrive(d)});
  ['pointerup','pointerleave','pointercancel'].forEach(ev=>b.addEventListener(ev,e=>{e.preventDefault();stopDrive()}));
});
$('btnStop').addEventListener('click',stopDrive);
document.addEventListener('keydown',e=>{
  const tag=(e.target.tagName||'').toLowerCase();if(tag==='input'||tag==='textarea')return;
  const map={ArrowUp:'forward',w:'forward',W:'forward',ArrowDown:'back',s:'back',S:'back',ArrowLeft:'left',a:'left',A:'left',ArrowRight:'right',d:'right',D:'right'};
  if(e.key===' '){e.preventDefault();stopDrive();return}
  const dir=map[e.key];if(!dir)return;e.preventDefault();if(!heldKeys.has(e.key)){heldKeys.add(e.key);startDrive(dir)}
});
document.addEventListener('keyup',e=>{if(heldKeys.has(e.key)){heldKeys.delete(e.key);if(heldKeys.size===0)stopDrive()}});
window.addEventListener('blur',()=>{heldKeys.clear();stopDrive()});
$('btnTour').addEventListener('click',()=>runDemo('tour'));
document.querySelectorAll('#modeBtns button').forEach(b=>b.addEventListener('click',()=>doMode(b.dataset.mode)));
async function doMode(m){const j=await post('/api/mode?value='+m);if(j){toast(j.message);setLast(j.message)}}
async function doEstop(v){const j=await post('/api/estop?value='+v);if(j){toast(j.message);setLast(j.message)}}
async function runDemo(name){const j=await post('/api/demo?name='+name+'&speed='+speed());if(j&&j.ok)setLast(j.message)}
async function goNav(x,y){
  if(x===undefined){x=parseFloat($('navX').value);y=parseFloat($('navY').value)}
  if(!isFinite(x)||!isFinite(y)){toast('请输入有效坐标');return}
  const j=await post('/api/nav?x='+x+'&y='+y);if(j){toast(j.message);setLast(j.message)}
}
async function say(t){const el=$('voice');const s=t||el.value.trim();if(!s)return;el.value='';const j=await post('/api/voice?text='+encodeURIComponent(s));if(j&&j.ok)setLast(j.message)}
async function refresh(){
  try{
    const s=await (await fetch('/api/state')).json();
    $('mode').textContent=MODE_CN[s.mode]||s.mode;
    $('px').textContent=s.x.toFixed(2);$('py').textContent=s.y.toFixed(2);
    $('yaw').textContent=(s.yaw*180/Math.PI).toFixed(0)+'°';
    $('v').textContent=s.v.toFixed(2);
    document.querySelectorAll('#modeBtns button').forEach(b=>b.classList.toggle('active',b.dataset.mode===s.mode));
    estopLatched=!!s.estop;
    $('estopTxt').textContent=estopLatched?'已锁存':'未触发';
    $('estopChip').className='chip '+(estopLatched?'warn':'ok');
    $('fab').classList.toggle('latched',estopLatched);
    if(s.nav&&s.nav!=='idle'){$('navChip').style.display='';$('navTxt').textContent=s.nav;$('navChip').className='chip '+(s.nav==='成功'?'ok':(s.nav==='失败'?'warn':'run'))}
    else $('navChip').style.display='none';
    const html=(s.chat&&s.chat.length)?s.chat.map(c=>'<div class="msg '+(c.role==='user'?'user':'bot')+'">'+(c.role==='user'?'🧑 ':'🤖 ')+esc(c.text)+'</div>').join(''):'<div class="msg empty">还没有对话</div>';
    if(html!==lastChat){lastChat=html;const c=$('chat');c.innerHTML=html;c.scrollTop=c.scrollHeight}
  }catch(e){}
}
function esc(s){return String(s).replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]))}
async function health(){
  try{
    const h=await (await fetch('/api/health')).json();
    [['hVideo','video'],['hProbe','probe'],['hCloud','cloud']].forEach(([id,k])=>{$(id).className='dot '+(h[k]?'ok':'bad')});
  }catch(e){}
}
function tickCam(){$('cam').src='/cam.jpg?t='+Date.now()}
function tickMap(){$('map').src='/map.png?t='+Date.now()}
refresh();health();tickCam();tickMap();
setInterval(refresh,500);setInterval(health,2000);setInterval(tickCam,400);setInterval(tickMap,1500);
</script></body></html>"""

PLACEHOLDER_SVG = """<svg xmlns="http://www.w3.org/2000/svg" width="640" height="360">
<rect width="100%" height="100%" fill="#0b1220"/>
<text x="50%" y="50%" fill="#8fa3bf" font-size="20" font-family="sans-serif"
 text-anchor="middle">{text}</text></svg>"""


def normalize_mode(raw: str) -> str:
    s = (raw or '').strip()
    if not s:
        return '-'
    try:
        obj = json.loads(s)
        if isinstance(obj, dict):
            for k in ('mode', 'current_mode', 'value'):
                if k in obj and isinstance(obj[k], str):
                    return obj[k]
    except Exception:
        pass
    return s[:40]


class ConsoleNode(Node):
    def __init__(self):
        super().__init__('sim_console')
        self.lock = threading.Lock()
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.mode = '-'
        self.estop = False
        self.nav_status = 'idle'
        self.nav_remaining = None
        self.chat = []
        self._stop_ev = None
        self._demo_ev = None
        self._nav_future = None
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)
        self.create_subscription(String, '/cerberus/mode/state', self._on_mode, 10)
        self.create_subscription(String, '/cerberus/voice/reply', self._on_reply, 10)
        self.create_subscription(BatteryState, '/battery_state', lambda m: None, 5)
        self.pub_teleop = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.pub_voice = self.create_publisher(String, '/sim/voice_input', 10)
        self.mode_cli = self.create_client(SetMode, '/cerberus/mode/set_mode')
        self.estop_cli = self.create_client(SetBool, '/chassis/estop')
        self.nav_cli = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def _on_odom(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.x, self.y, self.yaw = p.x, p.y, yaw
            self.v = m.twist.twist.linear.x

    def _on_mode(self, m):
        with self.lock:
            self.mode = normalize_mode(m.data)

    def _on_reply(self, m):
        text = m.data
        try:
            obj = json.loads(text)
            if isinstance(obj, dict) and isinstance(obj.get('text'), str):
                text = obj['text']
        except Exception:
            pass
        with self.lock:
            self.chat.append({'role': 'bot', 'text': text})
            self.chat = self.chat[-30:]

    def state(self):
        with self.lock:
            return {'x': self.x, 'y': self.y, 'yaw': self.yaw, 'v': self.v,
                    'mode': self.mode, 'estop': self.estop,
                    'nav': self.nav_status, 'nav_remaining': self.nav_remaining,
                    'chat': list(self.chat)}

    def call(self, cli, req, timeout=2.0):
        if not cli.service_is_ready():
            return None, '服务未就绪（仿真可能还在启动）'
        fut = cli.call_async(req)
        ev = threading.Event()
        fut.add_done_callback(lambda _f: ev.set())
        if not ev.wait(timeout):
            return None, '服务超时'
        try:
            return fut.result(), None
        except Exception as exc:
            return None, str(exc)

    def set_mode(self, mode):
        if mode not in ('idle', 'teleop', 'follow', 'waypoint', 'estop'):
            return {'ok': False, 'message': '未知模式'}
        req = SetMode.Request()
        req.mode = mode
        req.vision_enabled = False
        req.enable_classes = []
        res, err = self.call(self.mode_cli, req)
        if res is None:
            return {'ok': False, 'message': err}
        msg = getattr(res, 'message', '')
        return {'ok': bool(res.success),
                'message': f'模式→{mode}：{msg or ("成功" if res.success else "失败")}'}

    def set_estop(self, value):
        req = SetBool.Request()
        req.data = bool(value)
        res, err = self.call(self.estop_cli, req)
        if res is None:
            return {'ok': False, 'message': err}
        ok = bool(res.success)
        if ok:
            with self.lock:
                self.estop = bool(value)
        return {'ok': ok,
                'message': ('🛑 急停已锁存，车不会动' if value else '✅ 急停已解除，可以继续开')
                if ok else '急停操作失败'}

    def publish_twist(self, v, w):
        tw = Twist()
        tw.linear.x = float(v)
        tw.angular.z = float(w)
        self.pub_teleop.publish(tw)

    def stop(self):
        if self._stop_ev is not None:
            self._stop_ev.set()
        if self._demo_ev is not None:
            self._demo_ev.set()
        self.publish_twist(0.0, 0.0)
        return {'ok': True, 'message': '已停止'}

    def _ensure_teleop(self):
        st = self.state()
        if st['mode'] == 'teleop':
            return True, None
        r = self.set_mode('teleop')
        if not r['ok']:
            return False, r
        time.sleep(0.15)
        return True, None

    @staticmethod
    def _vel_for(direction, speed=1.0):
        table = {
            'forward': (0.20, 0.0), 'back': (-0.15, 0.0),
            'left': (0.0, 0.7), 'right': (0.0, -0.7),
        }
        if direction not in table:
            return None
        v, w = table[direction]
        s = max(0.3, min(1.5, float(speed)))
        return v * s, w * s

    def start_drive(self, direction, speed=1.0):
        vel = self._vel_for(direction, speed)
        if vel is None:
            return {'ok': False, 'message': '未知方向'}
        ok, err = self._ensure_teleop()
        if not ok:
            return err
        self.stop()
        ev = threading.Event()
        self._stop_ev = ev
        v, w = vel

        def run():
            while not ev.is_set():
                self.publish_twist(v, w)
                ev.wait(0.05)
            self.publish_twist(0.0, 0.0)

        threading.Thread(target=run, daemon=True).start()
        names = {'forward': '前进', 'back': '后退', 'left': '左转', 'right': '右转'}
        return {'ok': True, 'message': f'正在{names[direction]}（松开按钮即停）'}

    def run_demo(self, name, speed=1.0):
        ok, err = self._ensure_teleop()
        if not ok:
            return err
        self.stop()
        ev = threading.Event()
        self._stop_ev = ev
        self._demo_ev = ev
        if name == 'tour':
            seq = [('forward', 1.2), ('left', 1.4), ('right', 1.4), ('back', 1.0)]
        else:
            seq = [('forward', 1.4), ('left', 1.2), ('back', 1.0)]

        def run():
            for d, dur in seq:
                if ev.is_set():
                    break
                vel = self._vel_for(d, speed)
                end = time.monotonic() + dur
                while time.monotonic() < end and not ev.is_set():
                    self.publish_twist(*vel)
                    ev.wait(0.05)
                self.publish_twist(0.0, 0.0)
                ev.wait(0.25)
            self.publish_twist(0.0, 0.0)

        threading.Thread(target=run, daemon=True).start()
        return {'ok': True, 'message': '自动走一圈：前进→转向→后退'}

    def go_nav(self, x, y):
        if not self.nav_cli.wait_for_server(timeout_sec=1.0):
            return {'ok': False, 'message': 'Nav2 还没就绪，请等启动完成（约 40 秒）后再试'}
        if self.state()['mode'] != 'waypoint':
            r = self.set_mode('waypoint')
            if not r['ok']:
                return r
            time.sleep(0.15)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.w = 1.0
        with self.lock:
            self.nav_status = '导航中'
            self.nav_remaining = None

        def on_feedback(fb):
            try:
                with self.lock:
                    self.nav_remaining = float(fb.feedback.distance_remaining)
            except Exception:
                pass

        fut = self.nav_cli.send_goal_async(goal, feedback_callback=on_feedback)
        fut.add_done_callback(self._on_goal_sent)
        return {'ok': True, 'message': f'导航出发：目标 ({x:.2f}, {y:.2f})'}

    def _on_goal_sent(self, fut):
        try:
            handle = fut.result()
        except Exception:
            with self.lock:
                self.nav_status = '失败'
            return
        if handle is None or not handle.accepted:
            with self.lock:
                self.nav_status = '失败'
            return
        handle.get_result_async().add_done_callback(self._on_nav_done)

    def _on_nav_done(self, fut):
        try:
            status = fut.result().status
            # action_msgs/GoalStatus: 4=SUCCEEDED, 5=CANCELED, 6=ABORTED
            if status == 4:
                ns = '成功'
            elif status == 5:
                ns = '已取消'
            else:
                ns = '失败'
        except Exception:
            ns = '失败'
        with self.lock:
            self.nav_status = ns
            self.nav_remaining = None

    def say(self, text):
        text = (text or '').strip()
        if not text:
            return {'ok': False, 'message': '请输入内容'}
        m = String()
        m.data = text
        self.pub_voice.publish(m)
        with self.lock:
            self.chat.append({'role': 'user', 'text': text})
            self.chat = self.chat[-30:]
        return {'ok': True, 'message': f'已发送：{text}（等云端回复…）'}


class Handler(BaseHTTPRequestHandler):
    node = None

    def log_message(self, fmt, *args):
        pass

    def _json(self, obj, code=200):
        data = json.dumps(obj, ensure_ascii=False).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _proxy(self, url, ctype, label):
        try:
            with _OPENER.open(url, timeout=1.5) as r:
                data = r.read()
        except Exception:
            data = PLACEHOLDER_SVG.format(text=label).encode('utf-8')
            ctype = 'image/svg+xml; charset=utf-8'
        self.send_response(200)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def _health_url(self, url):
        try:
            with _OPENER.open(url, timeout=0.5) as r:
                return 200 <= r.status < 300
        except Exception:
            return False

    def do_GET(self):
        path = urllib.parse.urlparse(self.path).path
        if path in ('/', '/index.html'):
            data = PAGE.encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        elif path == '/api/state':
            self._json(self.node.state())
        elif path == '/api/health':
            self._json({
                'video': self._health_url('http://127.0.0.1:8090/health'),
                'probe': self._health_url('http://127.0.0.1:8095/health'),
                'cloud': self._health_url('http://127.0.0.1:8300/health'),
            })
        elif path == '/cam.jpg':
            self._proxy('http://127.0.0.1:8090/snapshot', 'image/jpeg', '摄像头画面启动中…')
        elif path == '/map.png':
            self._proxy('http://127.0.0.1:8095/map.png', 'image/png', 'SLAM 地图启动中…')
        else:
            self._json({'ok': False, 'message': 'not found'}, 404)

    def do_POST(self):
        u = urllib.parse.urlparse(self.path)
        q = urllib.parse.parse_qs(u.query)
        one = lambda k, d='': (q.get(k) or [d])[0]
        try:
            if u.path == '/api/drive_start':
                res = self.node.start_drive(one('dir'), float(one('speed', '1')))
            elif u.path == '/api/drive':
                res = self.node.start_drive(one('dir'), float(one('speed', '1')))
                if res['ok']:
                    time.sleep(float(one('duration', '0.7')))
                    self.node.stop()
            elif u.path == '/api/stop':
                res = self.node.stop()
            elif u.path == '/api/demo':
                res = self.node.run_demo(one('name', 'demo'), float(one('speed', '1')))
            elif u.path == '/api/mode':
                res = self.node.set_mode(one('value'))
            elif u.path == '/api/estop':
                res = self.node.set_estop(one('value').lower() in ('1', 'true', 'yes'))
            elif u.path == '/api/voice':
                res = self.node.say(one('text'))
            elif u.path == '/api/nav':
                res = self.node.go_nav(float(one('x', '1.2')), float(one('y', '0')))
            else:
                res = {'ok': False, 'message': 'not found'}
        except Exception as exc:
            res = {'ok': False, 'message': f'参数错误：{exc}'}
        self._json(res)


def _spin_forever(executor, node):
    while rclpy.ok():
        try:
            executor.spin_once(timeout_sec=0.05)
        except Exception:
            time.sleep(0.05)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=8765)
    args = ap.parse_args()

    rclpy.init()
    node = ConsoleNode()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=_spin_forever, args=(executor, node), daemon=True).start()

    Handler.node = node
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f'[sim_console] 打开浏览器访问 http://{args.host}:{args.port}/', flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        srv.shutdown()
        executor.shutdown()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
