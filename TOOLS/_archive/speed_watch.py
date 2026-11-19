#!/usr/bin/env python3
"""实时看各段速度，一段一行原地刷新，方便按模块单独排查。

链路分段（也是本脚本的四个模块）:
  cmd    上层意图      /cmd_vel（--cmd-topic 可改成 cmd_vel_mux）
  mcu    驱动 <-> MCU  /diagnostics 里的 target_*（下发目标）与 speed_*（回传实际轮速）
  odom   /odom         由 MCU 实际轮速积分出来的线/角速度（快，50Hz）
  ekf    /odometry/filtered  EKF 融合后，Nav2 实际用的是这个

判读口诀:
  cmd 有值而 mcu.target 为 0      -> 驱动没收到 cmd_vel（话题名/看门狗）
  target 非零而 speed 恒 0        -> MCU 收到目标但没驱动电机（使能位/MOTION_EN/死区）
  mcu.speed 有值而 odom 为 0      -> 串口上行帧没进来或积分被丢弃
  odom 与 ekf 差异大              -> EKF 配置/协方差问题

用法:
  python3 TOOLS/speed_watch.py                 # 四个模块全看
  python3 TOOLS/speed_watch.py -m mcu -m odom  # 只看指定模块
  python3 TOOLS/speed_watch.py -r 10           # 10Hz 刷新（默认 5Hz）
  Ctrl+C 退出
"""
import argparse
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

MODULES = ('cmd', 'mcu', 'odom', 'ekf')


class SpeedWatch(Node):
    def __init__(self, mods, cmd_topic):
        super().__init__('speed_watch')
        self.cmd = None
        self.cmd_t = 0.0
        self.mcu = {}
        self.mcu_t = 0.0
        self.odom = None
        self.odom_t = 0.0
        self.ekf = None
        self.ekf_t = 0.0
        self.diag_name = ''

        if 'cmd' in mods:
            self.create_subscription(Twist, cmd_topic, self._on_cmd, 10)
        if 'mcu' in mods:
            self.create_subscription(DiagnosticArray, '/diagnostics', self._on_diag, 10)
        if 'odom' in mods:
            self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        if 'ekf' in mods:
            self.create_subscription(Odometry, '/odometry/filtered', self._on_ekf, 10)

    def _on_cmd(self, m):
        self.cmd = (m.linear.x, m.angular.z)
        self.cmd_t = time.monotonic()

    def _on_diag(self, m):
        for st in m.status:
            if 'chassis' in st.name.lower():
                self.mcu = {v.key: v.value for v in st.values}
                self.diag_name = st.name
                self.mcu_t = time.monotonic()
                return

    def _on_odom(self, m):
        self.odom = m.twist.twist
        self.odom_t = time.monotonic()

    def _on_ekf(self, m):
        self.ekf = m.twist.twist
        self.ekf_t = time.monotonic()


def _f(v, width=6, signed=True):
    try:
        x = float(v)
    except (TypeError, ValueError):
        return f'{"-":>{width}}'
    return f'{x:+{width}.2f}' if signed else f'{x:{width}.2f}'


def _age(t):
    return '  --  ' if t == 0.0 else f'{time.monotonic() - t:5.1f}s'


def _row_cmd(n, topic):
    if n.cmd is None:
        return f'cmd   {topic:<16} 无消息'
    return f'cmd   {topic:<16} vx={_f(n.cmd[0])} m/s  wz={_f(n.cmd[1])} rad/s  age={_age(n.cmd_t)}'


def _row_mcu(n):
    kv = n.mcu
    if not kv:
        return 'mcu   /diagnostics    无 chassis 条目（驱动没起？）'
    tgt_l, tgt_r = kv.get('target_left_mmps'), kv.get('target_right_mmps')
    spd_l, spd_r = kv.get('speed_left_mmps'), kv.get('speed_right_mmps')
    extra = ' '.join(f'{k}={kv[k]}' for k in
                     ('state', 'flags', 'enabled', 'speed_trustworthy',
                      'fault_code', 'rx_err_cnt') if k in kv)
    return (f'mcu   target L={_f(tgt_l,5)} R={_f(tgt_r,5)} mm/s | '
            f'actual L={_f(spd_l,5)} R={_f(spd_r,5)} mm/s | {extra}')


def _row_twist(label, tw, t):
    if tw is None:
        return f'{label:<5} 无消息'
    return (f'{label:<5} vx={_f(tw.linear.x)} m/s  wz={_f(tw.angular.z)} rad/s'
            f'  age={_age(t)}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-m', '--module', action='append', choices=MODULES,
                    help='只订阅指定模块，可重复')
    ap.add_argument('--cmd-topic', default='cmd_vel',
                    help='cmd 模块订阅的话题，任务层启用时用 cmd_vel_mux')
    ap.add_argument('-r', '--rate', type=float, default=5.0, help='刷新频率 Hz')
    args = ap.parse_args()

    mods = tuple(args.module) if args.module else MODULES

    rclpy.init()
    node = SpeedWatch(mods, args.cmd_topic)
    period = 1.0 / max(0.5, args.rate)
    rows = {
        'cmd': lambda: _row_cmd(node, args.cmd_topic),
        'mcu': lambda: _row_mcu(node),
        'odom': lambda: _row_twist('odom', node.odom, node.odom_t),
        'ekf': lambda: _row_twist('ekf', node.ekf, node.ekf_t),
    }
    selected = [m for m in MODULES if m in mods]

    print(f'模块: {", ".join(selected)}   刷新 {args.rate:g}Hz   Ctrl+C 退出', flush=True)
    first = True
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if not first:
                print(f'\033[{len(selected)}A', end='', flush=True)
            first = False
            for m in selected:
                print(rows[m]().ljust(110)[:110], flush=True)
            time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        print()
        # timeout/SIGTERM 会先让 rclpy 关掉 context，这里再加一层保护，
        # 否则退出时会刷一段 RCLError 把最后一屏数据冲掉
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
