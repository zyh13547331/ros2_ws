#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""假设备端：没有实车/底盘时，用它把网页面板的链路点亮。

它扮演 remote_bridge 的对端：
  * 按 hz 发布 <prefix>/<device>/telemetry
  * 订阅 <prefix>/<device>/command，收到命令回一条 ack + event
  * 收到 teleop.cmd 后按 vx/wz 积分位姿，网页上能看到 x/y 在动（按住方向键才动）

用法
----
    python3 TOOLS/web/fake_device.py --broker 10.50.240.172       # 连远程 broker
    python3 TOOLS/web/fake_device.py                              # 连本机 127.0.0.1

屏幕会打印收到的每条命令，网页右侧「回执 / 事件」里出现同样的内容，
用来验证「网页 -> MQTT -> 车」和「车 -> MQTT -> 网页」两个方向都是通的。
"""

import argparse
import json
import math
import threading
import time

import paho.mqtt.client as mqtt

CMD_TIMEOUT = 1.5  # s：与 panel 发的 teleop.cmd ttl 对齐，超时就当松手


class FakeDevice:
    def __init__(self, args):
        self.prefix = args.prefix.strip('/')
        self.device = args.device
        self.hz = args.hz
        self.estop = False
        self.mode = 'idle'
        self.teleop = False
        self.vx = 0.0
        self.wz = 0.0
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_cmd = 0.0
        self.batt = 12.2
        self.t0 = time.time()
        # 真实传感器统计（底盘不在，雷达/相机在）：给网页看“雷达真的在转”
        self.scan_min = float('nan')
        self.scan_points = 0
        self.scan_ts = 0.0
        self.scan_count = 0
        self.scan_window = time.time()

        self.cmd_topic = f'{self.prefix}/{self.device}/command'
        self.client = mqtt.Client(client_id=f'fake-dev-{int(time.time())}')
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
        self.client.connect(args.broker, args.port, keepalive=30)

    # ---- MQTT ----
    def _on_connect(self, client, userdata, flags, rc):
        print(f'[mqtt] connected rc={rc}, broker={client._host}:{client._port}')
        if rc == 0:
            client.subscribe(self.cmd_topic, qos=1)
            print(f'[mqtt] subscribe {self.cmd_topic}')
            self.publish('event', {'type': 'online', 'src': 'fake_device'})

    def _on_message(self, client, userdata, msg):
        try:
            env = json.loads(msg.payload.decode('utf-8'))
        except ValueError:
            print(f'[cmd] 非 JSON: {msg.payload[:80]!r}')
            return
        ctype = env.get('command_type', '?')
        payload = env.get('payload') or {}
        print(f'[cmd] {ctype} {payload}')

        if ctype == 'safety.estop':
            self.estop, self.vx, self.wz, self.teleop = True, 0.0, 0.0, False
            self.mode = 'estop'
        elif ctype == 'safety.clear_estop':
            self.estop, self.mode = False, 'idle'
        elif ctype == 'teleop.enable':
            if not self.estop:
                self.teleop, self.mode = True, 'teleop'
        elif ctype == 'teleop.disable':
            self.teleop, self.vx, self.wz = False, 0.0, 0.0
            self.mode = 'idle'
        elif ctype == 'mode.set':
            self.mode = payload.get('mode', self.mode)
        elif ctype == 'teleop.cmd':
            if self.estop or not self.teleop:
                self.vx = self.wz = 0.0
            else:
                self.vx = float(payload.get('vx', 0.0))
                self.wz = float(payload.get('wz', 0.0))
                self.last_cmd = time.time()
            return  # 20Hz 级别，不回 ack，与 remote_bridge 约定一致
        elif ctype == 'follow.start':
            self.mode = 'follow'
        elif ctype in ('follow.stop', 'nav.cancel'):
            self.mode = 'idle'

        self.publish('ack', {'command_type': ctype, 'ok': True,
                             'mode': self.mode, 'estop': self.estop})

    def publish(self, suffix, payload):
        topic = f'{self.prefix}/{self.device}/{suffix}'
        payload = dict(payload, ts=time.time())
        self.client.publish(topic, json.dumps(payload), qos=1)

    def start_scan(self, topic):
        """订阅真实 /scan，只算最小距离、点数和帧率。"""
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from sensor_msgs.msg import LaserScan

        rclpy.init()
        node = Node('fake_device_scan')
        # 雷达驱动发布端是 BEST_EFFORT，订阅端必须匹配，否则一帧也收不到
        qos = QoSProfile(depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)

        def cb(msg):
            vals = [r for r in msg.ranges
                    if msg.range_min < r < msg.range_max and r == r]
            self.scan_min = min(vals) if vals else float('nan')
            self.scan_points = len(vals)
            self.scan_ts = time.time()
            self.scan_count += 1

        node.create_subscription(LaserScan, topic, cb, qos)
        threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
        print(f'[scan] 已订阅 {topic}', flush=True)

    # ---- 主循环 ----
    def step(self, dt):
        if self.last_cmd and time.time() - self.last_cmd > CMD_TIMEOUT:
            self.vx = self.wz = 0.0  # 松手/断流 -> 停
        if self.estop:
            self.vx = self.wz = 0.0
        self.yaw += self.wz * dt
        self.x += self.vx * math.cos(self.yaw) * dt
        self.y += self.vx * math.sin(self.yaw) * dt
        self.batt = max(10.5, self.batt - 0.00005)  # 缓慢掉电，好看

    def telemetry(self):
        now = time.time()
        if now - self.scan_window >= 2.0:
            self.scan_hz = self.scan_count / (now - self.scan_window)
            self.scan_count = 0
            self.scan_window = now
        return {
            'mode': self.mode,
            'estop': self.estop,
            'teleop': self.teleop,
            'mqtt_connected': True,
            'battery': {'percentage': round((self.batt - 10.5) / 2.1, 3)},
            'power': {'batt_v': round(self.batt, 2)},
            'chassis': {'gps_sat': 0, 'link_alive': True},
            'pose': {'x': round(self.x, 2), 'y': round(self.y, 2),
                     'yaw': round(math.degrees(self.yaw), 1)},
            'vel': {'vx': round(self.vx, 2), 'wz': round(self.wz, 2)},
            'sensors': {
                'scan_hz': round(getattr(self, 'scan_hz', 0.0), 1),
                'scan_min_m': (None if self.scan_min != self.scan_min
                               else round(self.scan_min, 2)),
                'scan_points': self.scan_points,
                'scan_age_s': (round(now - self.scan_ts, 1)
                               if self.scan_ts else None),
            },
            'uptime_s': round(time.time() - self.t0, 1),
        }

    def run(self):
        period = 1.0 / max(0.2, self.hz)
        last = time.time()
        self.client.loop_start()
        try:
            while True:
                now = time.time()
                self.step(now - last)
                last = now
                self.publish('telemetry', self.telemetry())
                time.sleep(period)
        except KeyboardInterrupt:
            print('\n[exit]')
        finally:
            self.client.loop_stop()


def main():
    p = argparse.ArgumentParser(description='假设备端（无硬件联调面板）')
    p.add_argument('--broker', default='127.0.0.1')
    p.add_argument('--port', type=int, default=1883)
    p.add_argument('--prefix', default='cerberus')
    p.add_argument('--device', default='cerberus_01')
    p.add_argument('--hz', type=float, default=2.0)
    p.add_argument('--scan', default='/scan',
                   help='订阅的激光话题；留空则不订阅')
    args = p.parse_args()
    dev = FakeDevice(args)
    if args.scan:
        dev.start_scan(args.scan)
    dev.run()


if __name__ == '__main__':
    main()
