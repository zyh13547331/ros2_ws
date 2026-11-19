#!/usr/bin/env python3
"""打印底盘诊断（/diagnostics 里 name 含 chassis 的那一条）的关键字段。

为什么单独做一个：/diagnostics 是一条很长的数组消息，里面混着 EKF 等
其它节点，ros2 topic echo 在板子上还经常起不来。这里只挑底盘那条，
把 fault_code / reset_reason / rx_err_cnt / target 与 speed 那几个
能直接定案的字段打成 key: value。

判读要点（见 x5_protocol.py 顶部协议表）:
  reset_reason  1=POR 上电复位  3=IWDG 看门狗复位  4=WWDG  5=LOWPOWER
  rx_err_cnt    下行解析错误累计，持续增长 => 我们发的帧 MCU 解不开
  target_*      驱动下发的目标轮速；speed_* 是 MCU 回的实际轮速
  两者长期「target 非零而 speed 恒 0」= MCU 收到目标但不驱动电机

用法:
  python3 TOOLS/chassis_diag.py
  python3 TOOLS/chassis_diag.py --seconds 10     # 连续采样，看计数是否在涨
"""
import argparse
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node

WATCH = (
    'state', 'flags', 'fault_code', 'reset_reason',
    'target_left_mmps', 'target_right_mmps',
    'speed_left_mmps', 'speed_right_mmps', 'speed_trustworthy',
    'enabled', 'estop_latched', 'cmd_vel_age_s',
    'rx_err_cnt', 'tx_drop_cnt', 'down_seq',
    'batt_v', 'imu_age_ms',
)


class Diag(Node):
    def __init__(self):
        super().__init__('chassis_diag')
        self.items = None
        self.create_subscription(DiagnosticArray, '/diagnostics', self._cb, 10)

    def _cb(self, msg):
        for st in msg.status:
            if 'chassis' in st.name.lower():
                self.items = (st.name, st.level, st.message, st.values)
                return


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=0.0,
                    help='>0 时每 2 秒采样一次，用于观察计数是否增长')
    args = ap.parse_args()

    rclpy.init()
    node = Diag()
    end = time.time() + max(8.0, args.seconds)
    last_print = 0.0
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
        if node.items and time.time() - last_print >= 2.0:
            last_print = time.time()
            name, level, message, values = node.items
            kv = {v.key: v.value for v in values}
            print(f'--- {name}  level={level}  message={message or "-"}')
            for key in WATCH:
                if key in kv:
                    print(f'  {key:<20} {kv[key]}')
            if args.seconds <= 0:
                break

    if node.items is None:
        print('[FAIL] 8s 内没收到 name 含 chassis 的 /diagnostics 条目：'
              'chassis_driver 没起，或 diagnostics 发布被关掉了')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
