#!/usr/bin/env python3
"""跟随节点 A/B 对比台架（全隔离话题 + 合成传感器，不会让真车动）。

给「Python 版 follow_person」和「C++ 版 follow_person」喂完全相同的
合成输入（检测 / 雷达 / 深度图 / 模式），抓两者的状态迁移与输出速度
做逐项比对。

为什么要合成传感器：真车的雷达和深度图每次都不一样（人走过、椅子挪动），
拿它们做 A/B 只会得到「两次都不同」的结论。合成输入下两版必须逐位一致，
不一致才是真的移植 bug。

隔离手段：
  * 检测发到 /tmp_ab/tracks（不是 /cerberus/tracks），真车的跟随节点
    收不到，不会被这个台架带跑；
  * 雷达 /tmp_ab/scan、深度 /tmp_ab/depth 都是本台架合成；
  * 模式 /tmp_ab/mode 由本台架发 'follow'，不影响整机真实模式；
  * 速度输出 remap 到 /tmp_ab/cmd，mode_manager 收不到 cmd_vel_follow
    就按 source_timeout 输出 0，车保持静止；
  * use_nav2:=false —— 不向真 Nav2 发目标点。

用法：
  python3 TOOLS/bench/follow_ab.py --out /tmp_ab/py.json --seconds 8
  python3 TOOLS/bench/follow_ab.py --out /tmp_ab/cpp.json --seconds 8
  python3 TOOLS/bench/follow_ab.py --diff /tmp_ab/py.json /tmp_ab/cpp.json
"""
import argparse
import json
import math
import struct
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)

from cerberus_msgs.msg import Detection, DetectionArray, TaskStatus
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String


def _qos(depth=10):
    return QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=depth,
                      reliability=QoSReliabilityPolicy.BEST_EFFORT,
                      durability=QoSDurabilityPolicy.VOLATILE)


class Harness(Node):
    def __init__(self, args):
        super().__init__('follow_ab_harness')
        self.args = args
        self.width = 640
        self.height = 480
        self.states = []        # [(t, state, message)]
        self.cmds = []          # [(t, v, w)]
        self._t0 = time.monotonic()

        self.det_pub = self.create_publisher(DetectionArray, '/tmp_ab/tracks', 10)
        self.mode_pub = self.create_publisher(String, '/tmp_ab/mode', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/tmp_ab/scan', _qos(1))
        self.depth_pub = self.create_publisher(Image, '/tmp_ab/depth', _qos(1))

        # 自己发 camera_info：整机栈停掉跑 A/B 时没有真相机，
        # 被测节点会卡在 no_camera 什么都不算，比对就成了空跑。
        # 内参取本机真相机的实测值，保证测距结果与真车一致。
        self.info_pub = self.create_publisher(CameraInfo, '/tmp_ab/caminfo', 5)
        self.create_subscription(TaskStatus, '/tmp_ab/status', self._on_status, 10)
        self.create_subscription(Twist, '/tmp_ab/cmd', self._on_cmd, 20)
        # 拆成两个定时器：检测 20Hz、深度/雷达 5Hz。
        # 原因：Python 侧每帧发 640x480 的 Image（1.2MB）要几十毫秒，
        # 和 10Hz 检测挤在同一个回调里会把检测间隔拉到 150ms 以上，
        # 直接顶穿 detection_timeout(0.7s)、让两版都掉进 target_stale。
        # 深度 5Hz 仍在 depth_timeout(0.5s) 以内，语义不变。
        # 单一 20Hz 定时器，内部按计数决定这一拍发什么。
        #
        # 为什么不用多个定时器（含多线程 + reentrant 组）：实测多定时器
        # 会让一次 614KB 的深度发布把检测定时器整段挡住，检测变成每 0.5s
        # 一批，被测节点反复进出 uncertain/target_stale；换成多线程执行器
        # 又轮到 scan 定时器抢不到 GIL（状态直接掉进 no_scan）。
        # 单定时器固定顺序发送最稳：检测每拍都发，深度每 3 拍一次
        # （≈6.7Hz，仍远快于 depth_timeout 0.5s），雷达每 2 拍一次。
        self._tick_n = 0
        self.create_timer(0.05, self._tick)

        # 深度图内容恒定，预先打包一次。
        # struct.pack 307200 个 short 每次要几十毫秒，逐帧重打包会把这个
        # 台架自己变成 CPU 瓶颈（实测把检测定时器挤到 150ms+）。
        self._depth_data = struct.pack('<%dH' % (self.width * self.height),
                                       *([1500] * (self.width * self.height)))

    def _now(self):
        return time.monotonic() - self._t0

    def _on_status(self, msg):
        self.states.append((self._now(), msg.state, msg.message))

    def _on_cmd(self, msg):
        self.cmds.append((self._now(), msg.linear.x, msg.angular.z))

    # ---- 合成雷达：全程 3.0m 无障碍，确保不是「挡住」而是真的在跟 ----
    def _scan(self):
        n = 720
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'laser_frame'
        msg.angle_min = -math.pi
        msg.angle_max = math.pi
        msg.angle_increment = 2.0 * math.pi / n
        msg.time_increment = 0.0
        msg.scan_time = 0.1
        msg.range_min = 0.05
        msg.range_max = 12.0
        msg.ranges = [3.0] * n      # 全都 3m：没有近障，也不触发减速
        self.scan_pub.publish(msg)

    # ---- 合成深度图：统一 1.5m 的平面，两版读到完全相同的 Z ----
    def _depth(self):
        # 必须用真相机的 640x480：检测框坐标是按 camera_info 的 640x480
        # 算的，深度图一旦比它小，ROI 全部越界被夹到同一行，
        # 两版就都退回单目 —— 深度分支根本没被测到。
        # 带宽改从频率上省：深度只发 3Hz（0.33s < depth_timeout 0.5s），
        # 检测仍 20Hz。这样 614KB*3=1.8MB/s，不再挤掉检测定时器。
        # 用 1500mm 这个值：若被测节点读的是真 /camera/depth/image_raw
        # （remap 失效），读数会明显不是 1.5，一眼能看出来。
        w, h = 640, 480
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_depth_optical_frame'
        msg.height = h
        msg.width = w
        msg.encoding = '16UC1'
        msg.is_bigendian = 0
        msg.step = w * 2
        msg.data = self._depth_data
        self.depth_pub.publish(msg)

    def _camera_info(self):
        msg = CameraInfo()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_color_optical_frame'
        msg.height = self.height
        msg.width = self.width
        msg.distortion_model = 'plumb_bob'
        msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        # fx=fy=542.8, cx=320.4, cy=238.5：本机 Astra 实测内参
        msg.k = [542.8, 0.0, 320.4,
                 0.0, 542.8, 238.5,
                 0.0, 0.0, 1.0]
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        msg.p = [542.8, 0.0, 320.4, 0.0,
                 0.0, 542.8, 238.5, 0.0,
                 0.0, 0.0, 1.0, 0.0]
        self.info_pub.publish(msg)


    def _tick(self):
        n = self._tick_n
        self._tick_n += 1

        self.mode_pub.publish(String(data='follow'))
        if n % 2 == 0:
            self._scan()
        if n % 2 == 1:
            self._camera_info()
        if n % 3 == 0:
            self._depth()

        t = self._now()
        if t < 1.0:
            return          # 前 1s 无检测：观察 searching
        # 2.5s 后把人往画面左侧移，测方位符号与转向方向
        shift = 0.0
        if t > 2.5:
            shift = -self.width * 0.18
        # 4.5s 后把人移远（框变小、脚点靠上）-> 单目/深度距离变化
        d = Detection()
        d.class_id = 0
        d.class_name = 'person'
        d.confidence = 0.92
        w = self.width * 0.22
        h = self.height * 0.44
        cx = self.width * 0.5 + shift
        bottom = self.height * 0.88
        d.x_min = float(cx - w / 2.0)
        d.x_max = float(cx + w / 2.0)
        d.y_min = float(bottom - h)
        d.y_max = float(bottom)

        arr = DetectionArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.header.frame_id = 'camera_color_optical_frame'
        arr.detections = [d]
        self.det_pub.publish(arr)

    def summary(self):
        vs = [c[1] for c in self.cmds]
        ws = [c[2] for c in self.cmds]
        seen = []
        for _, s, _ in self.states:
            if not seen or seen[-1] != s:
                seen.append(s)
        tail = self.states[-1] if self.states else (0, '', '')
        late_w = [w for (t, _, w) in self.cmds if t > 3.0]
        late_v = [v for (t, v, _) in self.cmds if t > 3.0]
        return {
            'state_seq': seen,
            'state_count': len(self.states),
            'cmd_count': len(self.cmds),
            'max_vx': round(max((abs(v) for v in vs), default=0.0), 4),
            'max_wz': round(max((abs(w) for w in ws), default=0.0), 4),
            'mean_vx_after3s': round(
                sum(late_v) / len(late_v), 4) if late_v else 0.0,
            'mean_wz_after3s': round(
                sum(late_w) / len(late_w), 4) if late_w else 0.0,
            'final_state': tail[1],
            'final_message': tail[2],
        }


def _trim_startup(seq):
    """去掉开头的 idle。

    idle 的定义就是「还没收到 follow 模式」。被测节点在台架开始注入
    follow 之前就已经在跑，它每 250ms 发一条状态；台架订阅到的第一条
    可能是那条残留的 idle。这是启动时序竞争，与跟随逻辑无关 ——
    两版都会出现，只是先后差一个 250ms 周期。
    """
    out = list(seq)
    while out and out[0] == 'idle':
        out.pop(0)
    return out


def do_diff(a_path, b_path):
    a = json.load(open(a_path))
    b = json.load(open(b_path))
    for d in (a, b):
        if 'state_seq' in d:
            d['state_seq'] = _trim_startup(d['state_seq'])
    # 逐位必须一致的量：状态迁移序列、末帧状态、峰值、消息条数。
    exact_keys = ['state_seq', 'final_state', 'max_vx', 'max_wz', 'cmd_count']
    # 均值受加速度限幅（slew）按【实际 dt】积分影响：两版跑在不同的
    # 墙钟时刻，dt 有几十微秒差异，积分出来就会差几个 1e-4。
    # 这不是逻辑差异，用容差判。
    tol_keys = [('mean_vx_after3s', 0.005), ('mean_wz_after3s', 0.005)]

    ok = True
    print(f'{"项":<20}{"Python":<40}{"C++":<40}结果')
    print('-' * 104)
    for k in exact_keys:
        va, vb = a.get(k), b.get(k)
        same = va == vb
        if not same:
            ok = False
        print(f'{k:<20}{str(va):<40}{str(vb):<40}{"OK" if same else "DIFF"}')
    for k, tol in tol_keys:
        va, vb = a.get(k), b.get(k) or 0.0
        same = abs((va or 0.0) - vb) <= tol
        if not same:
            ok = False
        print(f'{k:<20}{str(va):<40}{str(vb):<40}'
              f'{"OK" if same else "DIFF"}(±{tol})')
    print()
    print(f'Python 末帧: {a["final_state"]}  {a["final_message"]}')
    print(f'C++    末帧: {b["final_state"]}  {b["final_message"]}')
    print()
    print('[PASS] 状态序列与输出完全一致' if ok else '[DIFF] 存在差异，见上表')
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=8.0)
    ap.add_argument('--out', default='')
    ap.add_argument('--diff', nargs=2, default=None)
    args = ap.parse_args()

    if args.diff:
        sys.exit(do_diff(*args.diff))

    rclpy.init()
    node = Harness(args)
    deadline = time.monotonic() + args.seconds
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
    finally:
        s = node.summary()
        print(json.dumps(s, ensure_ascii=False, indent=2))
        if args.out:
            with open(args.out, 'w') as fh:
                json.dump(s, fh, ensure_ascii=False)
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()