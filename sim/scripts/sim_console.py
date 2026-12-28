#!/usr/bin/env python3
"""仿真演示控制台：本地网页按钮遥控 + 状态/摄像头/地图可视化。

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
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from std_srvs.srv import SetBool
from cerberus_msgs.srv import SetMode

PAGE = r"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Cerberus 仿真控制台</title>
<style>
*{box-sizing:border-box}
body{margin:0;font-family:system-ui,"Microsoft YaHei",sans-serif;background:#0f172a;color:#e2e8f0}
header{padding:10px 16px;background:#1e293b;display:flex;gap:18px;flex-wrap:wrap;align-items:center}
header b{font-size:16px}
.stat{font-size:13px;color:#94a3b8}.stat span{color:#e2e8f0;font-weight:600}
main{display:grid;grid-template-columns:minmax(320px,1fr) minmax(320px,1.2fr);gap:14px;padding:14px}
@media(max-width:900px){main{grid-template-columns:1fr}}
.card{background:#1e293b;border-radius:12px;padding:14px}
h2{margin:0 0 10px;font-size:14px;color:#94a3b8;font-weight:600}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;max-width:360px;margin:0 auto}
button{border:0;border-radius:10px;padding:16px 10px;font-size:16px;font-weight:600;color:#fff;background:#334155;cursor:pointer;user-select:none}
button:active{transform:scale(.97)}
.fwd{background:#2563eb}.back{background:#2563eb}
.left,.right{background:#0d9488}
.stop{background:#dc2626}.estop{background:#b91c1c}.clear{background:#16a34a}
.row{display:flex;gap:8px;flex-wrap:wrap;margin-top:10px}
.row button{padding:12px 14px;font-size:14px;flex:1}
.small{background:#475569}
input[type=text]{flex:1;min-width:160px;padding:12px;border-radius:10px;border:1px solid #475569;background:#0f172a;color:#e2e8f0;font-size:15px}
.reply{margin-top:10px;padding:10px;border-radius:10px;background:#0f172a;min-height:42px;font-size:14px;color:#a5f3fc}
img{width:100%;border-radius:10px;background:#000;display:block}
.imgs{display:grid;grid-template-columns:1fr 1fr;gap:10px}
@media(max-width:600px){.imgs{grid-template-columns:1fr}}
.log{font-size:12px;color:#94a3b8;margin-top:8px;min-height:18px}
</style></head><body>
<header>
  <b>🤖 Cerberus 仿真控制台</b>
  <div class="stat">模式 <span id="mode">-</span></div>
  <div class="stat">位置 x <span id="px">0.00</span> y <span id="py">0.00</span> yaw <span id="yaw">0</span>°</div>
  <div class="stat">速度 <span id="v">0.00</span> m/s</div>
  <div class="stat">电量 <span id="bat">-</span></div>
</header>
<main>
  <div>
    <div class="card">
      <h2>① 键盘/按钮开车（点一下走 0.7 秒，自动切 teleop）</h2>
      <div class="pad">
        <div></div><button class="fwd" onclick="drive('forward')">▲ 前进</button><div></div>
        <button class="left" onclick="drive('left')">◀ 左转</button>
        <button class="stop" onclick="stop_()">■ 停</button>
        <button class="right" onclick="drive('right')">▶ 右转</button>
        <div></div><button class="back" onclick="drive('back')">▼ 后退</button><div></div>
      </div>
    </div>
    <div class="card" style="margin-top:14px">
      <h2>② 模式切换 / 急停</h2>
      <div class="row">
        <button class="small" onclick="mode('idle')">待机 idle</button>
        <button class="small" onclick="mode('teleop')">遥控 teleop</button>
        <button class="small" onclick="mode('follow')">跟随 follow</button>
        <button class="small" onclick="mode('waypoint')">航点 waypoint</button>
      </div>
      <div class="row">
        <button class="estop" onclick="estop(true)">🛑 急停</button>
        <button class="clear" onclick="estop(false)">✅ 解除急停</button>
      </div>
      <div class="log" id="last">最近操作：-</div>
    </div>
    <div class="card" style="margin-top:14px">
      <h2>③ 语音/云端（文字模拟语音输入）</h2>
      <div class="row">
        <input type="text" id="voice" placeholder="输入一句话，比如：洗手间在哪" onkeydown="if(event.key==='Enter')voice()">
        <button class="fwd" style="flex:none;padding:12px 18px" onclick="voice()">发送</button>
      </div>
      <div class="row">
        <button class="small" onclick="voice('进入跟随')">进入跟随</button>
        <button class="small" onclick="voice('停下')">停下</button>
        <button class="small" onclick="voice('触发回退')">触发回退</button>
        <button class="small" onclick="voice('洗手间在哪')">洗手间在哪</button>
      </div>
      <div class="reply" id="reply">云端回复会显示在这里</div>
    </div>
  </div>
  <div>
    <div class="card">
      <h2>摄像头画面（每 0.4s 刷新）</h2>
      <img id="cam" alt="camera">
    </div>
    <div class="card" style="margin-top:14px">
      <h2>SLAM 地图（每 1.5s 刷新）</h2>
      <img id="map" alt="map">
    </div>
  </div>
</main>
<script>
let lastReply='';
async function post(u){try{const r=await fetch(u,{method:'POST'});const j=await r.json();setLast(j.message||j.ok?'成功':'完成');return j}catch(e){setLast('请求失败 '+e)}}
function setLast(s){document.getElementById('last').textContent='最近操作：'+s}
function drive(d){post('/api/drive?dir='+d+'&duration=0.7')}
function stop_(){post('/api/stop')}
function mode(m){post('/api/mode?value='+m)}
function estop(v){post('/api/estop?value='+v)}
function voice(t){const el=document.getElementById('voice');const s=t||el.value;if(!s)return;el.value='';post('/api/voice?text='+encodeURIComponent(s))}
async function refresh(){
  try{
    const r=await fetch('/api/state');const s=await r.json();
    document.getElementById('mode').textContent=s.mode||'-';
    document.getElementById('px').textContent=s.x.toFixed(2);
    document.getElementById('py').textContent=s.y.toFixed(2);
    document.getElementById('yaw').textContent=(s.yaw*180/Math.PI).toFixed(0);
    document.getElementById('v').textContent=s.v.toFixed(2);
    document.getElementById('bat').textContent=s.battery==null?'-':s.battery.toFixed(1)+'V';
    if(s.reply&&s.reply!==lastReply){lastReply=s.reply;document.getElementById('reply').textContent='🤖 '+s.reply}
  }catch(e){}
}
function tickCam(){document.getElementById('cam').src='/cam.jpg?t='+Date.now()}
function tickMap(){document.getElementById('map').src='/map.png?t='+Date.now()}
refresh();tickCam();tickMap();
setInterval(refresh,500);setInterval(tickCam,400);setInterval(tickMap,1500);
</script></body></html>"""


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
        self.battery = None
        self.mode = '-'
        self.reply = ''
        self._stop_drive = None
        self._drive_thread = None
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)
        self.create_subscription(String, '/cerberus/mode/state', self._on_mode, 10)
        self.create_subscription(String, '/cerberus/voice/reply', self._on_reply, 10)
        self.create_subscription(BatteryState, '/battery_state', self._on_batt, 5)
        self.pub_teleop = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.pub_voice = self.create_publisher(String, '/sim/voice_input', 10)
        self.mode_cli = self.create_client(SetMode, '/cerberus/mode/set_mode')
        self.estop_cli = self.create_client(SetBool, '/chassis/estop')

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
            self.reply = text

    def _on_batt(self, m):
        with self.lock:
            self.battery = float(m.voltage) if m.voltage > 0 else None

    def state(self):
        with self.lock:
            return {'x': self.x, 'y': self.y, 'yaw': self.yaw, 'v': self.v,
                    'battery': self.battery, 'mode': self.mode,
                    'reply': self.reply}

    def call(self, cli, req, timeout=2.0):
        if not cli.service_is_ready():
            return None, '服务未就绪'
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
        return {'ok': bool(res.success),
                'message': ('急停已触发' if value else '急停已解除')
                + ('' if res.success else '（失败）')}

    def publish_twist(self, v, w):
        tw = Twist()
        tw.linear.x = float(v)
        tw.angular.z = float(w)
        self.pub_teleop.publish(tw)

    def stop(self):
        t = self._stop_drive
        if t is not None:
            t.set()
        self.publish_twist(0.0, 0.0)
        return {'ok': True, 'message': '已停止'}

    def drive(self, direction, duration=0.7):
        table = {
            'forward': (0.18, 0.0), 'back': (-0.12, 0.0),
            'left': (0.0, 0.6), 'right': (0.0, -0.6),
        }
        if direction not in table:
            return {'ok': False, 'message': '未知方向'}
        st = self.state()
        if st['mode'] != 'teleop':
            r = self.set_mode('teleop')
            if not r['ok']:
                return r
            time.sleep(0.15)
        v, w = table[direction]
        self.stop()
        ev = threading.Event()
        self._stop_drive = ev

        def run():
            end = time.monotonic() + max(0.1, min(5.0, float(duration)))
            while time.monotonic() < end and not ev.is_set():
                self.publish_twist(v, w)
                ev.wait(0.05)
            self.publish_twist(0.0, 0.0)

        self._drive_thread = threading.Thread(target=run, daemon=True)
        self._drive_thread.start()
        names = {'forward': '前进', 'back': '后退', 'left': '左转', 'right': '右转'}
        return {'ok': True, 'message': f'{names[direction]} {duration:.1f}s'}

    def say(self, text):
        m = String()
        m.data = text
        self.pub_voice.publish(m)
        return {'ok': True, 'message': f'已发送：{text}'}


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

    def _proxy(self, url, ctype):
        try:
            with urllib.request.urlopen(url, timeout=1.5) as r:
                data = r.read()
            self.send_response(200)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)
        except Exception as exc:
            self._json({'ok': False, 'message': str(exc)}, 503)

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
        elif path == '/cam.jpg':
            self._proxy('http://127.0.0.1:8090/snapshot', 'image/jpeg')
        elif path == '/map.png':
            self._proxy('http://127.0.0.1:8095/map.png', 'image/png')
        else:
            self._json({'ok': False, 'message': 'not found'}, 404)

    def do_POST(self):
        u = urllib.parse.urlparse(self.path)
        q = urllib.parse.parse_qs(u.query)
        one = lambda k, d='': (q.get(k) or [d])[0]
        if u.path == '/api/drive':
            res = self.node.drive(one('dir'), float(one('duration', '0.7')))
        elif u.path == '/api/stop':
            res = self.node.stop()
        elif u.path == '/api/mode':
            res = self.node.set_mode(one('value'))
        elif u.path == '/api/estop':
            res = self.node.set_estop(one('value').lower() in ('1', 'true', 'yes'))
        elif u.path == '/api/voice':
            res = self.node.say(one('text'))
        else:
            res = {'ok': False, 'message': 'not found'}
        self._json(res)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=8765)
    args = ap.parse_args()

    rclpy.init()
    node = ConsoleNode()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(
        target=lambda: _spin_forever(executor, node), daemon=True)
    spin_thread.start()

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


def _spin_forever(executor, node):
    while rclpy.ok():
        try:
            executor.spin_once(timeout_sec=0.05)
        except Exception:
            time.sleep(0.05)


if __name__ == '__main__':
    main()
