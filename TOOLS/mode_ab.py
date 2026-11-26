#!/usr/bin/env python3
"""mode_manager Python vs C++ 的 A/B 台架。

全隔离：每个被测节点用独立的话题名 + 独立服务名，互不干扰、也不碰正在跑的真栈。

比对三样东西：
  1. /cmd_vel_mux 输出序列（每个探针点采样）
  2. set_mode / get_mode 的响应文案（去掉时间类数字后比对）
  3. 模式切换的副作用：nav/cancel 广播内容、静默窗口的存在
"""
import json
import os
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from cerberus_msgs.srv import SetMode

SRC = {   # 逻辑源名 -> 台架里的实际话题
    'nav2': '/ab/cmd_vel',
    'teleop': '/ab/cmd_vel_teleop',
}
OUT = '/ab/cmd_vel_mux'
CANCEL = '/ab/nav/cancel'

RESULTS = {}


class Bench(Node):
    def __init__(self, tag):
        super().__init__(f'ab_bench_{tag}')
        self.tag = tag
        self.last_out = None
        self.cancel_msgs = []
        self.state_msgs = []
        self.pubs = {k: self.create_publisher(Twist, v, 10) for k, v in SRC.items()}
        self.create_subscription(Twist, OUT, self._on_out, 50)
        self.create_subscription(String, CANCEL, self._on_cancel, 10)
        self.create_subscription(String, '/ab/mode/state', self._on_state, 10)
        self.set_mode = self.create_client(SetMode, '/ab/set_mode')
        self.get_mode = self.create_client(Trigger, '/ab/get_mode')

    def _on_out(self, msg):
        self.last_out = (msg.linear.x, msg.linear.y, msg.linear.z,
                         msg.angular.x, msg.angular.y, msg.angular.z)

    def _on_cancel(self, msg):
        self.cancel_msgs.append(msg.data)

    def _on_state(self, msg):
        self.state_msgs.append(msg.data)

    def spin(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def send(self, src, lin, ang):
        t = Twist()
        t.linear.x = float(lin)
        t.angular.z = float(ang)
        self.pubs[src].publish(t)

    def call_set(self, mode, classes=None):
        req = SetMode.Request()
        req.mode = mode
        req.enable_classes = list(classes or [])
        fut = self.set_mode.call_async(req)
        self.spin(0.6)
        assert fut.done(), f'set_mode({mode}) 超时'
        return fut.result()

    def call_get(self):
        fut = self.get_mode.call_async(Trigger.Request())
        self.spin(0.6)
        assert fut.done(), 'get_mode 超时'
        return fut.result()


def probe(b, label, samples=6, dt=0.05):
    """采样一段时间，返回最后一个输出 + 是否全程为 0。"""
    vals = []
    for _ in range(samples):
        b.spin(dt)
        if b.last_out is not None:
            vals.append(b.last_out)
    if not vals:
        return {'label': label, 'out': None}
    last = vals[-1]
    return {
        'label': label,
        'out': [round(v, 4) for v in last],
        'all_zero': all(all(abs(x) < 1e-9 for x in v) for v in vals),
        'n': len(vals),
    }


def run_suite(b):
    """跑同一套操作序列，返回全部观察结果。"""
    obs = []
    # 1. 启动即 idle，必须发 0
    obs.append(probe(b, 'idle 启动'))

    # 2. idle 下所有源发速度，必须仍然 0（源不激活）
    b.send('nav2', 0.3, 0.5)
    b.send('teleop', 0.3, 0.5)
    obs.append(probe(b, 'idle 下源发速度 -> 应 0'))

    # 3. 切 follow，静默窗口内应发 0
    r = b.call_set('follow')
    obs.append({'label': 'set follow', 'success': r.success,
                'msg': r.message.replace('视觉', 'V')})
    obs.append(probe(b, 'follow 静默窗口内', samples=4, dt=0.05))

    # 4. 静默窗口过后，nav2 源发速度 -> 应转发并限幅
    b.send('nav2', 0.30, 0.40)
    obs.append(probe(b, 'follow 正常转发 0.30/0.40'))

    # 5. 超限幅：linear 0.9 / angular 2.0 -> 削到 0.5 / 0.8
    b.send('nav2', 0.90, 2.00)
    obs.append(probe(b, 'follow 超限幅 0.9/2.0 -> 0.5/0.8'))

    # 6. 反向超限：-0.9 -> 削到 -0.1
    b.send('nav2', -0.90, 0.0)
    obs.append(probe(b, 'follow 反向 -0.9 -> -0.1'))

    # 7. 源超时：停发 0.6s（> source_timeout 0.4）-> 应发 0
    b.spin(0.65)
    obs.append(probe(b, 'follow 源超时 -> 应 0'))

    # 8. 恢复发速度 -> 应立刻恢复转发
    b.send('nav2', 0.20, 0.10)
    obs.append(probe(b, 'follow 源恢复 -> 0.20/0.10'))

    # 9. 切 teleop：应广播 nav cancel（follow 是 nav 模式）+ 静默
    b.cancel_msgs.clear()
    r = b.call_set('teleop')
    obs.append({'label': 'set teleop', 'success': r.success,
                'msg': r.message.replace('视觉', 'V')})
    obs.append({'label': 'teleop 后 nav/cancel', 'msgs': list(b.cancel_msgs)})
    obs.append(probe(b, 'teleop 静默窗口内', samples=4, dt=0.05))

    # 10. teleop 源发速度 -> 应转发；nav2 源此时是非激活，应被丢弃
    b.send('teleop', 0.15, 0.25)
    obs.append(probe(b, 'teleop 转发 0.15/0.25'))

    # 11. teleop 模式下 nav2 发速度不应影响输出
    b.send('teleop', 0.0, 0.0)
    b.spin(0.1)
    b.send('nav2', 0.45, 0.7)
    obs.append(probe(b, 'teleop 下 nav2 发速度 -> 应 0'))

    # 12. 切 estop -> 必须发 0，即使源还在发
    b.cancel_msgs.clear()
    r = b.call_set('estop')
    obs.append({'label': 'set estop', 'success': r.success,
                'msg': r.message.replace('视觉', 'V')})
    obs.append({'label': 'estop 后 nav/cancel（teleop 不是 nav 模式，应为空）',
                'msgs': list(b.cancel_msgs)})
    b.send('teleop', 0.5, 0.9)
    b.spin(0.6)
    obs.append(probe(b, 'estop 下源发速度 -> 应 0'))

    # 13. 非法模式 -> success=false
    r = b.call_set('dance')
    obs.append({'label': 'set dance（非法）', 'success': r.success,
                'msg': r.message})

    # 14. 大小写/空格容错
    r = b.call_set('  FOLLOW  ')
    obs.append({'label': 'set "  FOLLOW  "', 'success': r.success,
                'msg': r.message.replace('视觉', 'V')})

    # 15. 切到同一模式 -> "当前已是"
    r = b.call_set('follow')
    obs.append({'label': 'set follow 再来一次', 'success': r.success,
                'msg': r.message.replace('视觉', 'V')})

    # 16. get_mode
    r = b.call_get()
    obs.append({'label': 'get_mode', 'success': r.success, 'msg': r.message})
    return obs


def start_python():
    env = os.environ.copy()
    env['PYTHONPATH'] = '/root/ros2_ws/src/cerberus_task:' + env.get('PYTHONPATH', '')
    return subprocess.Popen(
        [sys.executable, '/root/ros2_ws/src/cerberus_task/cerberus_task/mode_manager.py',
         '--ros-args',
         '-p', 'initial_mode:=idle',
         '-p', 'source_follow:=/ab/cmd_vel',
         '-p', 'source_waypoint:=/ab/cmd_vel',
         '-p', 'source_teleop:=/ab/cmd_vel_teleop',
         '-p', 'output_topic:=/ab/cmd_vel_mux',
         '-p', 'cancel_topic:=/ab/nav/cancel',
         '-p', 'auto_vision:=false',
         '-r', '__node:=ab_mode_manager',
         '-r', '/cerberus/mode/set_mode:=/ab/set_mode',
         '-r', '/cerberus/mode/get_mode:=/ab/get_mode',
         '-r', '/cerberus/mode/state:=/ab/mode/state',
         ],
        env=env, stdout=open('/tmp/ab_py.log', 'w'), stderr=subprocess.STDOUT)


def start_cpp():
    return subprocess.Popen(
        ['/root/ros2_ws/install/cerberus_task_cpp/lib/cerberus_task_cpp/mode_manager',
         '--ros-args',
         '-p', 'initial_mode:=idle',
         '-p', 'source_follow:=/ab/cmd_vel',
         '-p', 'source_waypoint:=/ab/cmd_vel',
         '-p', 'source_teleop:=/ab/cmd_vel_teleop',
         '-p', 'output_topic:=/ab/cmd_vel_mux',
         '-p', 'cancel_topic:=/ab/nav/cancel',
         '-p', 'auto_vision:=false',
         '-r', '__node:=ab_mode_manager',
         '-r', '/cerberus/mode/set_mode:=/ab/set_mode',
         '-r', '/cerberus/mode/get_mode:=/ab/get_mode',
         '-r', '/cerberus/mode/state:=/ab/mode/state',
         ],
        stdout=open('/tmp/ab_cpp.log', 'w'), stderr=subprocess.STDOUT)


def measure(kind, starter):
    proc = starter()
    try:
        rclpy.init()
        b = Bench(kind)
        # 等服务就绪
        for _ in range(200):
            if b.set_mode.service_is_ready() and b.get_mode.service_is_ready():
                break
            b.spin(0.05)
        b.spin(1.0)     # 攒够发现时间
        return run_suite(b)
    finally:
        try:
            rclpy.shutdown()
        except Exception:
            pass
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()


def strip_time(s):
    import re
    return re.sub(r'\d+\.\d+s', '<T>s', str(s))


def main():
    py = measure('py', start_python)
    cpp = measure('cpp', start_cpp)
    ok = True
    for a, b in zip(py, cpp):
        same = True
        detail = []
        for k in set(a) | set(b):
            va, vb = a.get(k), b.get(k)
            if k == 'n':
                continue
            # 数量类（采样点）允许 ±1，其余逐位相同
            va2 = strip_time(va) if isinstance(va, str) else va
            vb2 = strip_time(vb) if isinstance(vb, str) else vb
            if va2 != vb2:
                same = False
                detail.append(f'    {k}: py={va!r} cpp={vb!r}')
        mark = 'OK  ' if same else 'DIFF'
        if not same:
            ok = False
        print(f'[{mark}] {a.get("label") or b.get("label")}')
        for d in detail:
            print(d)
    print()
    print('结果：' + ('两版逐项一致' if ok else '存在差异（见上）'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
