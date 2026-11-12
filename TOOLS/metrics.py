#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线指标：把一个 run 的 bag 算成一行可对比的数字。

为什么要有它
------------
"卡死率 0%"、"最小间距 0.3m" 这类结论如果靠看视频数，一是不可复现，
二是没法做重复实验和显著性检验。所以把口径固定在代码里：
同一个 bag 无论谁算、算几次，结果必须完全一样。

指标口径（写论文/汇报直接引用这几条定义）
------------------------------------------
stuck_time        期望速度 >0.02 m/s，但 2s 窗口内位移 <0.05m 的累计时长
stuck_ratio       stuck_time / 有效时长
min_clearance     /semantic_obstacles 在 base_footprint 下的最小水平距离
                  （只看 0 <= z <= 0.4 的足迹点，剔除身体高度上的噪声）
max_accel         /cmd_vel_mux 的一阶差分最大值（m/s²），反映"急刹"
brake_count       期望速度从 >0.10 掉到 <0.02 且未停车的次数
id_switch         目标（方位最接近 0 的框）track_id 变化次数
dist_total        /odom 累计位移（排除 >0.5m 的跳变，防定位重置）
mean_speed        dist_total / moving_time

用法
----
  python3 TOOLS/metrics.py runs/corridor_20261111_153000
  python3 TOOLS/metrics.py runs/*                 # 批量，汇总成一张表
  python3 TOOLS/metrics.py runs/x --csv out.csv   # 追加写 CSV

依赖：ROS 2 Humble 的 rosbag2_py / rclpy 序列化 / rosidl 运行时。
必须在 source 过 /opt/ros/humble/setup.bash 的终端里跑。
"""

import argparse
import csv
import glob
import math
import os
import sys
from dataclasses import dataclass, field, asdict

try:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except ImportError as exc:  # pragma: no cover - 环境问题不是逻辑问题
    sys.exit('需要 ROS 2 环境（rosbag2_py/rclpy）：先 source '
             f'/opt/ros/humble/setup.bash。原始错误：{exc}')

# cmd_vel 主题优先级：仲裁后的最终速度最能代表车实际怎么走
CMD_TOPICS = ('/cmd_vel_mux', '/cmd_vel', '/cmd_vel_follow', '/cmd_vel_teleop')
CLOUD_TOPIC = '/semantic_obstacles'
TRACKS_TOPIC = '/cerberus/tracks'
ODOM_TOPIC = '/odom'
MODE_TOPIC = '/cerberus/mode/state'

MOVE_EPS = 0.02          # m/s，低于它算"没要求动"
STUCK_WINDOW = 2.0       # s，卡死判定窗口
STUCK_DISP = 0.05        # m，窗口内位移小于它算卡住
BRAKE_HIGH = 0.10
BRAKE_LOW = 0.02
CLEARANCE_Z = (0.0, 0.40)


@dataclass
class Run:
    """一次实验的累计量。字段名就是 CSV 列名。"""
    bag: str = ''
    scenario: str = ''
    baseline: bool = False
    duration: float = 0.0
    dist_total: float = 0.0
    moving_time: float = 0.0
    mean_speed: float = 0.0
    stuck_time: float = 0.0
    stuck_ratio: float = 0.0
    max_accel: float = 0.0
    brake_count: int = 0
    min_clearance: float = float('nan')
    p5_clearance: float = float('nan')
    id_switch: int = 0
    unique_ids: int = 0
    max_speed: float = 0.0
    modes: str = ''
    notes: str = ''


@dataclass
class _Acc:
    """单遍扫描用的中间状态。"""
    t0: float = 0.0
    t1: float = 0.0
    last_cmd: tuple = None          # (t, vx)
    cmd_series: list = field(default_factory=list)
    odom_series: list = field(default_factory=list)
    clearances: list = field(default_factory=list)
    target_ids: list = field(default_factory=list)   # (t, id)
    modes: list = field(default_factory=list)        # (t, mode)


def _open_reader(bag_dir):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_dir, storage_id='sqlite3'),
        rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    return reader, types


def _scan(bag_dir):
    """单遍读完 bag，只保留指标需要的少量序列。"""
    reader, types = _open_reader(bag_dir)
    acc = _Acc()
    cmd_topic = next((t for t in CMD_TOPICS if t in types), None)
    needed = {t for t in (cmd_topic, ODOM_TOPIC, CLOUD_TOPIC, TRACKS_TOPIC,
                          MODE_TOPIC) if t in types}
    parsers = {}
    for topic in needed:
        cls = get_message(types[topic])
        parsers[topic] = (cls, cls.__module__)

    first = True
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic not in parsers:
            continue
        t = stamp * 1e-9
        if first:
            acc.t0 = t
            first = False
        acc.t1 = max(acc.t1, t)
        try:
            msg = deserialize_message(data, parsers[topic][0])
        except Exception:            # noqa: BLE001 - 单个坏帧不该毁掉整个 bag
            continue

        if topic == cmd_topic:
            vx = float(msg.linear.x)
            acc.cmd_series.append((t, vx))
        elif topic == ODOM_TOPIC:
            p = msg.pose.pose.position
            acc.odom_series.append((t, p.x, p.y))
        elif topic == CLOUD_TOPIC:
            _accumulate_clearance(acc, msg)
        elif topic == TRACKS_TOPIC:
            _accumulate_target_id(acc, msg)
        elif topic == MODE_TOPIC:
            acc.modes.append((t, str(msg.data)))
    return acc, cmd_topic


def _accumulate_clearance(acc, msg):
    """点云在 base_footprint 下，水平半径就是到车体的距离。"""
    try:
        from sensor_msgs_py import point_cloud2
    except ImportError:
        return
    points = point_cloud2.read_points_numpy(
        msg, field_names=('x', 'y', 'z'), skip_nans=True)
    if points.size == 0:
        return
    z = points[:, 2]
    mask = (z >= CLEARANCE_Z[0]) & (z <= CLEARANCE_Z[1])
    if not mask.any():
        return
    radius = (points[mask, 0] ** 2 + points[mask, 1] ** 2) ** 0.5
    # 点云里包含脚下 0.18m 的补洞圆盘，太近的值多半是自身足迹噪声
    radius = radius[radius > 0.10]
    if radius.size:
        acc.clearances.append(float(radius.min()))


def _accumulate_target_id(acc, msg):
    """取方位最接近正前方、置信度最高的框，作为被跟目标。"""
    best = None
    for det in msg.detections:
        if det.track_id == 0:
            continue
        cx = 0.5 * (det.x_min + det.x_max)
        score = (abs(cx), -float(det.confidence))
        if best is None or score < best[0]:
            best = (score, int(det.track_id))
    if best is not None:
        acc.target_ids.append(best[1])


def _analyse(acc, sim_time=False):
    """把序列折成指标。所有阈值都写在文件顶部，别在中途偷偷改。"""
    run = Run()
    run.duration = max(0.0, acc.t1 - acc.t0)

    # ---- 位移与速度 ----
    dist = 0.0
    moved_time = 0.0
    prev = None
    for t, x, y in acc.odom_series:
        if prev is not None:
            dt = t - prev[0]
            step = math.hypot(x - prev[1], y - prev[2])
            if 0.0 < dt < 1.0 and step < 0.5:
                dist += step
                if step / dt > MOVE_EPS:
                    moved_time += dt
        prev = (t, x, y)
    run.dist_total = dist
    run.moving_time = moved_time
    run.mean_speed = dist / moved_time if moved_time > 0 else 0.0

    # ---- 急刹 ----
    peak = 0.0
    brakes = 0
    prev_cmd = None
    max_speed = 0.0
    for t, vx in acc.cmd_series:
        max_speed = max(max_speed, abs(vx))
        if prev_cmd is not None:
            dt = t - prev_cmd[0]
            if 1e-3 < dt < 0.5:
                peak = max(peak, abs(vx - prev_cmd[1]) / dt)
            # 从"明确要走"掉到"基本停住"，且没有给倒车
            if (prev_cmd[1] > BRAKE_HIGH and -0.01 <= vx < BRAKE_LOW
                    and t - prev_cmd[0] < 0.5):
                brakes += 1
        prev_cmd = (t, vx)
    run.max_accel = peak
    run.brake_count = brakes
    run.max_speed = max_speed

    # 车根本没动：不是“方法有效”，是实验条件没成立。
    # 典型原因：画面里没有人 → 跟随不提交 Nav2 目标 → /cmd_vel 一条消息都没有。
    if run.duration > 10.0 and run.dist_total < 0.05:
        run.notes = 'NO_MOTION'

    # ---- 卡死：每个"要求动"的采样点上，回看 STUCK_WINDOW 内车有没有动 ----
    stuck = 0.0
    if acc.odom_series and len(acc.cmd_series) > 1:
        odom = acc.odom_series
        oi = 0
        for i in range(1, len(acc.cmd_series)):
            t, vx = acc.cmd_series[i]
            dt = t - acc.cmd_series[i - 1][0]
            if vx <= MOVE_EPS or not 0.0 < dt < 0.5:
                continue
            # 当前时刻最近的 odom
            while oi + 1 < len(odom) and odom[oi + 1][0] <= t:
                oi += 1
            b = odom[oi]
            if b[0] < t - 0.2:
                continue            # 里程计停了，别用它算位移
            # 窗口起点
            a_idx = oi
            while a_idx > 0 and odom[a_idx][0] > t - STUCK_WINDOW:
                a_idx -= 1
            a = odom[a_idx]
            if b[0] - a[0] < STUCK_WINDOW * 0.5:
                continue            # 数据不足半个窗口，不下结论
            if math.hypot(b[1] - a[1], b[2] - a[2]) < STUCK_DISP:
                stuck += dt
    run.stuck_time = stuck
    run.stuck_ratio = stuck / run.duration if run.duration > 0 else 0.0

    # ---- 最小间距 ----
    if acc.clearances:
        values = sorted(acc.clearances)
        run.min_clearance = values[0]
        run.p5_clearance = values[max(0, int(len(values) * 0.05) - 1)]

    # ---- ID 切换 ----
    switches = 0
    prev_id = None
    for track_id in acc.target_ids:
        if prev_id is not None and track_id != prev_id:
            switches += 1
        prev_id = track_id
    run.id_switch = switches
    run.unique_ids = len({i for i in acc.target_ids})

    # ---- 模式时间线 ----
    timeline = []
    prev_mode = None
    for _t, mode in acc.modes:
        if mode != prev_mode:
            timeline.append(mode)
            prev_mode = mode
    run.modes = '>'.join(timeline)
    if sim_time:
        run.notes = 'sim_time'
    return run


def _scenario_from_path(path):
    """runs/<场景>_<时间戳> -> 场景名；run.json 里有就以它为准。"""
    import json
    meta = os.path.join(path, 'run.json')
    if os.path.isfile(meta):
        try:
            with open(meta, 'r', encoding='utf-8') as handle:
                data = json.load(handle)
            return str(data.get('scenario', '')), bool(data.get('baseline', False))
        except (OSError, ValueError):
            pass
    name = os.path.basename(os.path.normpath(path))
    scenario = name.rsplit('_', 2)[0] if name.count('_') >= 2 else name
    return scenario, name.endswith('_baseline')


def _print_table(runs):
    cols = ('scenario', 'baseline', 'duration', 'dist_total', 'max_speed',
            'stuck_ratio', 'min_clearance', 'max_accel', 'brake_count',
            'id_switch', 'modes', 'notes')
    widths = {c: max(len(c), *(len(_fmt(getattr(r, c))) for r in runs))
              for c in cols}
    line = '  '.join(c.ljust(widths[c]) for c in cols)
    print(line)
    print('-' * len(line))
    for run in runs:
        print('  '.join(_fmt(getattr(run, c)).ljust(widths[c]) for c in cols))


def _fmt(value):
    if isinstance(value, bool):
        return 'Y' if value else 'N'
    if isinstance(value, float):
        if math.isnan(value):
            return 'n/a'
        return f'{value:.3f}'
    return str(value)


def main():
    parser = argparse.ArgumentParser(description='把 bag 算成可对比的指标')
    parser.add_argument('bags', nargs='+', help='bag 目录或通配符')
    parser.add_argument('--csv', default='', help='追加写入的 CSV 路径')
    args = parser.parse_args()

    paths = []
    for pattern in args.bags:
        matched = sorted(glob.glob(pattern))
        paths.extend(matched or [pattern])

    runs = []
    for path in paths:
        if not os.path.isdir(path):
            print(f'跳过（不是目录）：{path}', file=sys.stderr)
            continue
        try:
            acc, cmd_topic = _scan(path)
        except Exception as exc:      # noqa: BLE001 - 一个坏 bag 不该中断批量
            print(f'跳过（读取失败）：{path}：{exc}', file=sys.stderr)
            continue
        if cmd_topic is None:
            print(f'{path}: 没有 cmd_vel 话题，指标不可信', file=sys.stderr)
        run = _analyse(acc)
        run.bag = os.path.basename(os.path.normpath(path))
        run.scenario, run.baseline = _scenario_from_path(path)
        runs.append(run)

    if not runs:
        sys.exit('没有可分析的 bag')

    _print_table(runs)

    if args.csv:
        new_file = not os.path.isfile(args.csv)
        fields = list(asdict(runs[0]).keys())
        with open(args.csv, 'a', newline='', encoding='utf-8') as handle:
            writer = csv.DictWriter(handle, fieldnames=fields)
            if new_file:
                writer.writeheader()
            for run in runs:
                writer.writerow(asdict(run))
        print(f'\n已追加 {len(runs)} 行 -> {args.csv}')


if __name__ == '__main__':
    main()
