#!/usr/bin/env python3
"""抖振 A/B 对照采集与指标脚本（E1/E2/E4 用）。

把「抖振关/开、死区参数、热调度参数、里程计平滑参数」下的三组对照固定下来，
自动采 /odom /imu /cmd_vel /diagnostics /battery_state 并算 M1–M10 子集指标。

用法（先 source ROS 环境）：
  # 1) 在线驱动 + 采集（真车架空，或 pty 假底盘）：
  python3 TOOLS/bench/dither_ab.py drive --out /tmp/e1_a.csv \
      --vx 0.08 --wz 0.0 --seconds 20
  # 原地转扫描（E2）：
  python3 TOOLS/bench/dither_ab.py drive --out /tmp/e2_c.csv \
      --wz 0.25 --seconds 15 --send-topic /cmd_vel
  # 2) 离线把多份 CSV 汇总/对比：
  python3 TOOLS/bench/dither_ab.py analyze /tmp/e1_a.csv /tmp/e1_b.csv
  # 3) E4（步 10 温升/热调度影子）：架空连续 dither 5 分钟，看 thermal 时间线
  #    （重标后应约 95s WARN / 166s DERATE / 276s LIMIT；红线：不得低于死区掉转）
  python3 TOOLS/bench/dither_ab.py drive --out /tmp/e4_shadow.csv \
      --vx 0.08 --seconds 300
  # 结果 JSON 里 metrics.thermal = {first_seen_s, state_counts, peak_est,
  #                                  max_gap_frames, batt_mv_min}

说明：
  * 只发 /cmd_vel（默认）或 --send-topic 指定话题；不调用任何安全服务。
  * drive 结束必发 0 速度并等待 0.5s，避免车保持最后速度。
  * 记录的 diagnostics 字段用于核对 deadband/dither 实际生效值与 batt_mv。
  * 指标（mm/s、rad/s）：平均/峰值/纹波峰峰值、跟踪误差 MAE/RMSE/相对误差，
    由 /odom twist 与期间平均 cmd 对比。
"""
import argparse
import csv
import json
import math
import os
import sys
import time

try:
    import rclpy
    from rclpy.node import Node
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import BatteryState, Imu
except ImportError as exc:  # pragma: no cover
    print(f'缺少 ROS 2 Python 环境（{exc}）。请先 source /opt/ros/humble/setup.bash',
          file=sys.stderr)
    raise

FIELDS = [
    't', 'vx_cmd', 'wz_cmd', 'vx_odom', 'wz_odom', 'wz_imu',
    'left_meas', 'right_meas', 'left_cmd', 'right_cmd',
    'left_raw', 'right_raw',
    'state', 'flags', 'batt_mv', 'batt_pct',
    'deadband', 'dither_enabled',
    # 【2026-12-29 步 10/E4】热调度时间线（影子阶段也照写，便于重标）
    'thermal_state', 'thermal_est', 'derate_ratio', 'stall_proxy', 'thermal_gap',
]


class Recorder(Node):
    def __init__(self, send_topic, send_rate_hz=50.0):
        super().__init__('dither_ab_recorder')
        self.pub = self.create_publisher(Twist, send_topic, 10)
        self.vx_cmd = 0.0
        self.wz_cmd = 0.0
        self.rows = []
        self.diag = {}
        self.batt = {}
        self.last_odom = None
        self.last_imu_wz = float('nan')
        self.t0 = time.monotonic()
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)
        self.create_subscription(Imu, '/imu', self._on_imu, 20)
        self.create_subscription(DiagnosticArray, '/diagnostics', self._on_diag, 10)
        self.create_subscription(BatteryState, '/battery_state', self._on_batt, 10)
        self.send_period = 1.0 / send_rate_hz
        self._next_send = time.monotonic()

    # ---- 回调 ----
    def _on_odom(self, msg):
        self.last_odom = msg
        self._record()

    def _on_imu(self, msg):
        self.last_imu_wz = float(msg.angular_velocity.z)

    def _on_diag(self, msg):
        for st in msg.status:
            if st.name.startswith('chassis_driver'):
                self.diag = {kv.key: kv.value for kv in st.values}

    def _on_batt(self, msg):
        self.batt = {'batt_mv': int(round(msg.voltage * 1000))
                     if msg.present else 0,
                     'batt_pct': int(round(msg.percentage * 100))
                     if not math.isnan(msg.percentage) else 255}

    # ---- 记录 ----
    def _record(self):
        od = self.last_odom
        if od is None:
            return
        vx = od.twist.twist.linear.x
        wz = od.twist.twist.angular.z
        try:
            left = int(self.diag.get('speed_left_mmps', 0))
            right = int(self.diag.get('speed_right_mmps', 0))
            lcmd = int(self.diag.get('effective_left_mmps',
                                     self.diag.get('target_left_mmps', 0)))
            rcmd = int(self.diag.get('effective_right_mmps',
                                     self.diag.get('target_right_mmps', 0)))
            lraw = int(self.diag.get('target_left_mmps', 0))
            rraw = int(self.diag.get('target_right_mmps', 0))
        except ValueError:
            left = right = lcmd = rcmd = lraw = rraw = 0
        self.rows.append({
            't': round(time.monotonic() - self.t0, 4),
            'vx_cmd': self.vx_cmd,
            'wz_cmd': self.wz_cmd,
            'vx_odom': round(vx, 5),
            'wz_odom': round(wz, 5),
            'wz_imu': (round(self.last_imu_wz, 5)
                       if math.isfinite(self.last_imu_wz) else ''),
            'left_meas': left,
            'right_meas': right,
            'left_cmd': lcmd,
            'right_cmd': rcmd,
            'left_raw': lraw,
            'right_raw': rraw,
            'state': self.diag.get('state', ''),
            'flags': self.diag.get('flags', ''),
            'batt_mv': self.batt.get('batt_mv',
                                     self.diag.get('batt_mv', '')),
            'batt_pct': self.batt.get('batt_pct',
                                      self.diag.get('batt_pct', '')),
            'deadband': '',
            'dither_enabled': self.diag.get('dither_active', ''),
            'thermal_state': self.diag.get('thermal_state', ''),
            'thermal_est': self.diag.get('thermal_est', ''),
            'derate_ratio': self.diag.get('derate_ratio', ''),
            'stall_proxy': self.diag.get('stall_proxy', ''),
            'thermal_gap': self.diag.get('thermal_gap', ''),
        })

    # ---- 驱动 ----
    def run(self, vx, wz, seconds, rate=50.0):
        twist = Twist()
        twist.linear.x = float(vx)
        twist.angular.z = float(wz)
        self.vx_cmd, self.wz_cmd = float(vx), float(wz)
        end = time.monotonic() + seconds
        while time.monotonic() < end and rclpy.ok():
            now = time.monotonic()
            if now >= self._next_send:
                self.pub.publish(twist)
                self._next_send = now + self.send_period
            rclpy.spin_once(self, timeout_sec=0.005)
        self.vx_cmd = self.wz_cmd = 0.0
        stop = Twist()
        stop_end = time.monotonic() + 0.5
        while time.monotonic() < stop_end and rclpy.ok():
            self.pub.publish(stop)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.04)


def write_csv(path, rows):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)


def _stats(vals):
    if not vals:
        return {'n': 0}
    v = sorted(vals)
    n = len(v)
    mean = sum(v) / n
    var = sum((x - mean) ** 2 for x in v) / n
    return {
        'n': n, 'mean': mean, 'min': v[0], 'max': v[-1],
        'pp': v[-1] - v[0], 'rms': math.sqrt(var),
    }


def _thermal_block(rows):
    """E4（M2a 热调度）时间线：各档首次到达时刻 / 温升峰值 / 脉冲间隔 / 最低电压。

    步 10 重标后各档对应的"连续满幅 dither 时长"约为
    WARN 95s / DERATE 166s / LIMIT 276s（见 TOOLS/check/BASELINE.md §7.1）。
    """
    if not rows or not any(r.get('thermal_state') for r in rows):
        return None
    t0 = float(rows[0]['t'])
    first, counts = {}, {}
    peak, max_gap, min_mv = 0.0, 0, None
    for r in rows:
        st = r.get('thermal_state') or ''
        if st and st not in first:
            first[st] = round(float(r['t']) - t0, 2)
        if st:
            counts[st] = counts.get(st, 0) + 1
        for key, cast, agg in (('thermal_est', float, 'max'),
                               ('thermal_gap', int, 'max')):
            try:
                v = cast(float(r.get(key) or 0))
            except ValueError:
                continue
            if agg == 'max' and key == 'thermal_est':
                peak = max(peak, v)
            elif agg == 'max':
                max_gap = max(max_gap, v)
        try:
            mv = int(float(r.get('batt_mv') or 0))
        except ValueError:
            mv = 0
        if mv > 0:
            min_mv = mv if min_mv is None else min(min_mv, mv)
    return {
        'first_seen_s': first,
        'state_counts': counts,
        'peak_est': round(peak, 2),
        'max_gap_frames': max_gap,
        'batt_mv_min': min_mv,
    }


def _metric_block(rows):
    """M1/M2/M3 子集 + 纹波（全部由 CSV 可复算）。"""
    out = {}
    # 排除起步/结束的过渡：取中间 60% 作为稳态窗口
    n = len(rows)
    if n < 10:
        return {'n': n}
    lo, hi = int(n * 0.2), int(n * 0.8)
    win = rows[lo:hi]
    l = [float(r['left_meas']) for r in win]
    rr = [float(r['right_meas']) for r in win]
    vx_od = [float(r['vx_odom']) * 1000.0 for r in win]  # m/s -> mm/s
    wz_od = [float(r['wz_odom']) for r in win]
    wz_imu = [float(r['wz_imu']) for r in win if r['wz_imu'] != '']
    vx_cmd = float(win[len(win) // 2]['vx_cmd']) * 1000.0
    wz_cmd = float(win[len(win) // 2]['wz_cmd'])
    out['n'] = n
    out['window_n'] = len(win)
    out['left'] = _stats(l)
    out['right'] = _stats(rr)
    out['vx_odom_mmps'] = _stats(vx_od)
    out['wz_odom'] = _stats(wz_od)
    out['wz_imu'] = _stats(wz_imu)
    # 单轮等效指令（与底盘差速公式一致：track=324，只做展示用）
    out['cmd'] = {'vx_mmps': vx_cmd, 'wz_radps': wz_cmd}
    # 跟踪误差：以 odom 为准，对比命令
    err_v = [x - vx_cmd for x in vx_od]
    err_w = [x - wz_cmd for x in wz_od]
    out['m1'] = {
        'mae_mmps': sum(abs(e) for e in err_v) / len(err_v),
        'rmse_mmps': math.sqrt(sum(e * e for e in err_v) / len(err_v)),
        'rel_pct': (100.0 * abs(out['vx_odom_mmps']['mean'] - vx_cmd) /
                    abs(vx_cmd)) if abs(vx_cmd) > 1e-6 else None,
    }
    out['wz_track_err'] = {
        'mae_radps': sum(abs(e) for e in err_w) / len(err_w),
        'rmse_radps': math.sqrt(sum(e * e for e in err_w) / len(err_w)),
    }
    out['batt_mv'] = win[len(win) // 2].get('batt_mv', '')
    out['dither_enabled'] = win[len(win) // 2].get('dither_enabled', '')
    tb = _thermal_block(rows)
    if tb:
        out['thermal'] = tb
    return out


def cmd_drive(args):
    rclpy.init()
    node = Recorder(args.send_topic, args.rate)
    try:
        print(f'采集中：topic={args.send_topic} vx={args.vx} wz={args.wz} '
              f'{args.seconds}s ...')
        node.run(args.vx, args.wz, args.seconds, args.rate)
        metrics = _metric_block(node.rows)
        write_csv(args.out, node.rows)
        meta = {
            'out': args.out, 'vx': args.vx, 'wz': args.wz,
            'seconds': args.seconds, 'send_topic': args.send_topic,
            'rate_hz': args.rate,
            'argv': sys.argv,
            'metrics': metrics,
        }
        meta_path = os.path.splitext(args.out)[0] + '.json'
        with open(meta_path, 'w', encoding='utf-8') as f:
            json.dump(meta, f, ensure_ascii=False, indent=2)
        print(json.dumps(metrics, ensure_ascii=False, indent=2))
        print(f'CSV -> {args.out}\nMETA -> {meta_path}')
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


def cmd_analyze(args):
    for path in args.csvs:
        rows = []
        with open(path, newline='', encoding='utf-8') as f:
            for r in csv.DictReader(f):
                rows.append(r)
        m = _metric_block(rows)
        print(json.dumps({'file': path, 'metrics': m},
                         ensure_ascii=False, indent=2))
    return 0


def main():
    ap = argparse.ArgumentParser(description='抖振 A/B 采集与指标')
    sub = ap.add_subparsers(dest='cmd', required=True)

    p = sub.add_parser('drive', help='在线驱动并采集')
    p.add_argument('--out', required=True, help='输出 CSV 路径')
    p.add_argument('--vx', type=float, default=0.0, help='线速度 m/s')
    p.add_argument('--wz', type=float, default=0.0, help='角速度 rad/s')
    p.add_argument('--seconds', type=float, default=15.0)
    p.add_argument('--rate', type=float, default=50.0, help='下发频率 Hz')
    p.add_argument('--send-topic', default='/cmd_vel',
                   help='下发话题，默认 /cmd_vel；整机任务层用 /cmd_vel_teleop')
    p.set_defaults(func=cmd_drive)

    p = sub.add_parser('analyze', help='离线下算 CSV 指标')
    p.add_argument('csvs', nargs='+')
    p.set_defaults(func=cmd_analyze)

    args = ap.parse_args()
    sys.exit(args.func(args))


if __name__ == '__main__':
    main()
