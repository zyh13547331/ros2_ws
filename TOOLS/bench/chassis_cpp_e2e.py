#!/usr/bin/env python3
"""临时端到端自检：用 pty 假装底盘，验证 C++ 底盘驱动的收/发行为。

不接硬件也能验证的项：
  * 上行帧解析 -> /odom、/imu、/ultrasonic/*、/battery_state 频率与数值
  * odom 位姿随轮速前进、TF odom->base_footprint 有发布
  * 下行帧 CRC/序号/使能位/急停锁存/watchdog 行为
用法（板上）：
  bash -c 'source /opt/ros/humble/setup.bash && source /root/ros2_ws/install/setup.bash
           && python3 /root/ros2_ws/TOOLS/bench/chassis_cpp_e2e.py'
跑完自己退出；任何一项 FAIL 都会打印出来。
"""
import collections
import os
import pty
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu, LaserScan, Range
from std_srvs.srv import SetBool

# x5_protocol.py 只有一份，在仓库根目录（与 rdk_x5_comm.py 同目录）。
# 本文件在 TOOLS/bench/ 下，往上三级才是根；TOOLS/ 下那个副本已删除。
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))))
from x5_protocol import (  # noqa: E402
    CMD_CLEAR_ESTOP, CMD_ENABLE, CMD_ESTOP_LATCH, FrameStreamParser, build_up,
    parse_down,
)

COUNTS = collections.Counter()
STATE = {'last_odom_x': 0.0, 'first_odom_x': None}
DOWN = []            # 收到的下行帧
RUN = {'stop': False}
FAILS = []


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name + ((' | ' + str(detail)) if detail != '' else ''),
          flush=True)
    if not ok:
        FAILS.append(name)


class Sub(Node):
    def __init__(self):
        super().__init__('cpp_chassis_e2e')
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(Imu, 'imu', self.on_imu, 10)
        self.create_subscription(BatteryState, 'battery_state', self.on_batt, 10)
        self.create_subscription(Range, 'ultrasonic/left', self.on_us, 10)
        self.create_subscription(Twist, 'cmd_vel', lambda m: None, 10)
        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_scan = self.create_publisher(LaserScan, '/scan', 10)
        self.scan_enabled = True
        self.create_timer(0.1, self.publish_scan)
        self.cli = self.create_client(SetBool, 'chassis/estop')

    def publish_scan(self):
        if self.scan_enabled:
            msg = LaserScan()
            msg.range_min = 0.1
            msg.range_max = 10.0
            msg.ranges = [1.0]
            self.pub_scan.publish(msg)

    def on_odom(self, msg):
        COUNTS['odom'] += 1
        STATE['last_odom_x'] = msg.pose.pose.position.x
        if STATE['first_odom_x'] is None:
            STATE['first_odom_x'] = msg.pose.pose.position.x

    def on_imu(self, msg):
        COUNTS['imu'] += 1
        STATE['imu_w'] = msg.angular_velocity.z

    def on_batt(self, msg):
        COUNTS['batt'] += 1
        STATE['batt_v'] = msg.voltage

    def on_us(self, msg):
        COUNTS['us'] += 1
        STATE['us'] = msg.range


def spin_for(node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)


def writer(fd):
    seq = 1
    # 按绝对时刻排程，模拟固件 104Hz（10ms 周期）。
    # 用 sleep(0.01) 累加实测只有 ~78Hz，会把降频阀值的预期带偏。
    next_t = time.monotonic()
    while not RUN['stop']:
        # RUN + LINK_OK + MOTION_EN，两轮同速 200mm/s
        frame = build_up(seq=seq, t_ms=seq * 10, state=2, flags=0x03,
                         speed_left=200, speed_right=200, yaw=0.0,
                         us_left=50, us_center=40, us_right=60,
                         us_age_10ms=1, batt_mv=11800, batt_pct=88)
        try:
            os.write(fd, frame)
            COUNTS['up_write'] += 1
        except OSError:
            break
        seq = (seq + 1) & 0xFFFF
        next_t += 0.0096
        dt = next_t - time.monotonic()
        if dt > 0:
            time.sleep(dt)


def reader(fd):
    parser = FrameStreamParser('down')
    while not RUN['stop']:
        try:
            data = os.read(fd, 256)
        except OSError:
            break
        if data:
            DOWN.extend(parser.feed(data))


def flags_hist(seconds_from, seconds_to, t0):
    out = []
    for t, cmd in DOWN:
        if seconds_from <= t - t0 <= seconds_to:
            out.append(cmd)
    return out


def main():
    master, slave = pty.openpty()
    slave_name = os.ttyname(slave)
    print('pty:', slave_name)

    env = dict(os.environ)
    proc = subprocess.Popen(
        ['ros2', 'run', 'cerberus_chassis_cpp', 'chassis_driver', '--ros-args',
         '-p', 'port:=' + slave_name,
         '-p', 'seq_file:=/tmp/_cpp_chassis_seq',
         '-p', 'odom_rate:=50.0', '-p', 'imu_rate:=50.0',
         '-p', 'ultrasonic_rate:=10.0', '-p', 'battery_rate:=1.0',
         '-p', 'lidar_watchdog_enabled:=true',
         '-p', 'lidar_scan_timeout:=0.5',
         '-p', 'lidar_startup_grace:=1.0'],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

    seq_parser = None
    globals()['seq_parser'] = seq_parser
    t0 = time.monotonic()
    th_w = threading.Thread(target=writer, args=(master,), daemon=True)
    th_w.start()

    def tap():   # 记录下行帧到达时刻
        parser = FrameStreamParser('down')
        while not RUN['stop']:
            try:
                data = os.read(master, 256)
            except OSError:
                break
            if data:
                for raw in parser.feed(data):
                    cmd = parse_down(raw)
                    if cmd is not None:
                        DOWN.append((time.monotonic(), cmd))

    th_r = threading.Thread(target=tap, daemon=True)
    th_r.start()

    rclpy.init()
    node = Sub()
    try:
        # 0) 等节点真正起来（ros2 run 启动要 1~2s），否则测出来的频率被启动耗时摊薄
        wait_end = time.monotonic() + 20.0
        while COUNTS['odom'] < 3 and time.monotonic() < wait_end:
            rclpy.spin_once(node, timeout_sec=0.05)
        print('节点已就绪，开始计时', flush=True)
        COUNTS.clear()
        STATE['first_odom_x'] = STATE['last_odom_x']

        # 1) 采 2.5s 上行 -> 各部频率
        spin_for(node, 2.5)
        check('odom_rate≈50Hz', 40 <= COUNTS['odom'] / 2.5 <= 56, COUNTS['odom'] / 2.5)
        check('imu_rate≈50Hz', 40 <= COUNTS['imu'] / 2.5 <= 56, COUNTS['imu'] / 2.5)
        check('ultrasonic_rate≈10Hz', 8.0 <= COUNTS['us'] / 2.5 <= 12.5, COUNTS['us'] / 2.5)
        check('battery_rate≈1Hz', 1 <= COUNTS['batt'] <= 4, COUNTS['batt'])
        print('上行写入 %.1fHz' % (COUNTS['up_write'] / 2.5), flush=True)
        check('odom 前进', (STATE['last_odom_x'] or 0.0) > 0.05, STATE['last_odom_x'])
        check('超声 0.5m', abs(STATE.get('us', 0) - 0.5) < 1e-3, STATE.get('us'))

        # 2) 下行帧合法性 + 序号递增
        cmds = [c for _, c in DOWN]
        check('下行帧已收到', len(cmds) > 10, len(cmds))
        seqs = [c.seq for c in cmds]
        jumps = sum(1 for a, b in zip(seqs, seqs[1:]) if ((b - a) & 0xFFFF) != 1)
        check('下行序号连续', jumps == 0, 'jumps=%d' % jumps)

        # 3) 未收到 cmd_vel 时不应使能
        last = cmds[-1] if cmds else None
        check('初始未使能', last is not None and not (last.flags & CMD_ENABLE),
              hex(last.flags) if last else 'none')

        # 4) 发 cmd_vel -> 使能位
        t_cmd = time.monotonic()
        msg = Twist()
        msg.linear.x = 0.2
        node.pub_cmd.publish(msg)
        spin_for(node, 0.4)
        seg = flags_hist(0.1, 0.4, t_cmd)
        check('cmd_vel 后置 ENABLE', any(c.flags & CMD_ENABLE for c in seg),
              hex(seg[-1].flags) if seg else 'none')
        check('目标轮速 200mm/s', any(c.target_left == 200 for c in seg),
              seg[-1].target_left if seg else 'none')

        # 5) 急停锁存
        if node.cli.wait_for_service(timeout_sec=3.0):
            req = SetBool.Request()
            req.data = True
            t_es = time.monotonic()
            fut = node.cli.call_async(req)
            end = time.monotonic() + 2.0
            while not fut.done() and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.02)
            spin_for(node, 0.3)
            seg = flags_hist(0.0, 0.4, t_es)
            check('急停置 ESTOP_LATCH', any(c.flags & CMD_ESTOP_LATCH for c in seg),
                  hex(seg[-1].flags) if seg else 'none')
            check('急停后取消 ENABLE', all(not (c.flags & CMD_ENABLE) for c in seg))
            req.data = False
            t_cl = time.monotonic()
            fut = node.cli.call_async(req)
            end = time.monotonic() + 2.0
            while not fut.done() and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.02)
            spin_for(node, 0.3)
            seg = flags_hist(0.0, 0.4, t_cl)
            check('解除急停发 CLEAR_ESTOP',
                  any(c.flags & CMD_CLEAR_ESTOP for c in seg))
        else:
            check('急停服务存在', False)

        # 6) watchdog：0.5s 不再发 cmd_vel -> 取消 ENABLE
        msg2 = Twist()
        msg2.linear.x = 0.2
        node.pub_cmd.publish(msg2)
        spin_for(node, 0.2)
        t_wd = time.monotonic()
        spin_for(node, 1.2)
        seg = flags_hist(0.9, 1.2, t_wd)
        check('watchdog 关使能', seg and all(not (c.flags & CMD_ENABLE) for c in seg),
              hex(seg[-1].flags) if seg else 'none')
        check('watchdog 目标归零', seg and all(c.target_left == 0 for c in seg),
              seg[-1].target_left if seg else 'none')

        # 7) scan 看门狗：失流锁存急停，雷达恢复后仍须人工清除
        node.scan_enabled = False
        t_scan_loss = time.monotonic()
        end = t_scan_loss + 1.0
        while time.monotonic() < end:
            node.pub_cmd.publish(msg2)
            rclpy.spin_once(node, timeout_sec=0.02)
        seg = flags_hist(0.0, 1.0, t_scan_loss)
        check('scan 失流锁存急停',
              seg and any(c.flags & CMD_ESTOP_LATCH for c in seg),
              hex(seg[-1].flags) if seg else 'none')
        stale_seg = flags_hist(0.6, 1.0, t_scan_loss)
        check('scan 失流期间拒绝使能',
              stale_seg and all(not (c.flags & CMD_ENABLE) for c in stale_seg))

        req = SetBool.Request()
        req.data = False
        fut = node.cli.call_async(req)
        end = time.monotonic() + 2.0
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
        check('雷达未恢复时拒绝清除急停',
              fut.done() and not fut.result().success)

        node.scan_enabled = True
        spin_for(node, 0.7)
        t_recovered = time.monotonic() - 0.7
        seg = flags_hist(0.0, 0.7, t_recovered)
        check('雷达恢复后仍保持锁存',
              seg and all(not (c.flags & CMD_ENABLE) for c in seg)
              and all(not (c.flags & CMD_CLEAR_ESTOP) for c in seg))
        t_clear = time.monotonic()
        fut = node.cli.call_async(req)
        end = time.monotonic() + 2.0
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
        spin_for(node, 0.2)
        seg = flags_hist(0.0, 0.2, t_clear)
        check('雷达恢复后人工清除急停',
              fut.done() and fut.result().success
              and any(c.flags & CMD_CLEAR_ESTOP for c in seg),
              (f'service={fut.result().success if fut.done() else "pending"} '
               f'message={fut.result().message if fut.done() else ""} '
               f'frames={len(seg)}'))
    finally:
        RUN['stop'] = True
        time.sleep(0.1)
        exc = sys.exc_info()
        node.destroy_node()
        rclpy.shutdown()
        proc.terminate()
        try:
            out = proc.communicate(timeout=5)[0]
        except subprocess.TimeoutExpired:
            proc.kill()
            out = ''
        print('--- node log tail ---')
        print('\n'.join((out or '').strip().splitlines()[-25:]))
        print('--- 结果 ---')
        if exc[1] is not None:
            import traceback
            print('EXCEPTION:')
            traceback.print_exception(*exc)
        if FAILS:
            print('FAILED:', ', '.join(FAILS))
            sys.exit(1)
        print('ALL PASS')


if __name__ == '__main__':
    try:
        main()
    except Exception:  # noqa: BLE001
        import traceback
        traceback.print_exc()
        sys.exit(1)
