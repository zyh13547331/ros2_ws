#!/usr/bin/env python3
"""单个 bag 的细粒度体检：看跟随节点状态机到底在干什么。

metrics.py 只给汇总数字（dist_total / stuck_ratio），当车「原地打转」时
这些数字看不出原因。本脚本把 /cerberus/task/status 的 state 直方图、
最后若干条状态原文、以及 cmd_vel_mux 的 vx/wz 分布打出来。

用法:
  python3 TOOLS/inspect_run.py runs/corridor_20261111_200407
  python3 TOOLS/inspect_run.py runs/xxx --tail 25
"""
import argparse
import math
import sys
from collections import Counter

try:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except ImportError as exc:  # pragma: no cover
    print(f'需要 ROS 2 环境（rosbag2_py/rclpy）：先 source /opt/ros/humble/setup.bash。原始错误：{exc}')
    sys.exit(1)


def open_reader(path):
    reader = rosbag2_py.SequentialReader()
    storage = rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3')
    reader.open(storage, rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    return reader, types


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--tail', type=int, default=15)
    args = ap.parse_args()

    reader, types = open_reader(args.bag)
    cache = {}

    states = Counter()
    status_lines = []
    vx_hist = Counter()
    wz_hist = Counter()
    odom_xy = []
    odom_yaw = []
    odom_twist = []
    mux_n = 0

    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic not in ('/cerberus/task/status', '/cmd_vel_mux', '/odom'):
            continue
        if topic not in cache:
            try:
                cache[topic] = get_message(types[topic])
            except Exception as exc:
                print(f'跳过 {topic}：{exc}')
                cache[topic] = None
        cls = cache[topic]
        if cls is None:
            continue
        msg = deserialize_message(raw, cls)

        if topic == '/cerberus/task/status':
            states[msg.state] += 1
            status_lines.append(f'[{msg.state}] {msg.message}')
        elif topic == '/cmd_vel_mux':
            mux_n += 1
            vx_hist[round(abs(msg.linear.x), 2)] += 1
            wz_hist[round(abs(msg.angular.z), 2)] += 1
        else:
            p = msg.pose.pose.position
            odom_xy.append((p.x, p.y))
            q = msg.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            odom_yaw.append(yaw)
            odom_twist.append(float(msg.twist.twist.linear.x))

    print(f'== {args.bag} ==')
    print(f'\n-- /cerberus/task/status 共 {sum(states.values())} 条，状态分布 --')
    for state, n in states.most_common():
        print(f'  {state:<16} {n}')

    if status_lines:
        print(f'\n-- 最后 {args.tail} 条状态原文 --')
        for line in status_lines[-args.tail:]:
            print('  ' + line)

    if mux_n:
        print(f'\n-- /cmd_vel_mux 共 {mux_n} 帧 --')
        zero_vx = vx_hist.get(0.0, 0)
        print(f'  线速度 |vx|=0 的帧: {zero_vx}（{100.0 * zero_vx / mux_n:.0f}%）')
        top_vx = sorted(vx_hist.items(), key=lambda kv: -kv[1])[:5]
        top_wz = sorted(wz_hist.items(), key=lambda kv: -kv[1])[:5]
        print('  |vx| 最常见: ' + ', '.join(f'{v:.2f}({n})' for v, n in top_vx))
        print('  |wz| 最常见: ' + ', '.join(f'{v:.2f}({n})' for v, n in top_wz))

    if odom_xy:
        x0, y0 = odom_xy[0]
        x1, y1 = odom_xy[-1]
        span = max(math.hypot(x - x0, y - y0) for x, y in odom_xy)
        print(f'\n-- /odom 轨迹 --')
        print(f'  起点 ({x0:+.3f}, {y0:+.3f})  终点 ({x1:+.3f}, {y1:+.3f})')
        print(f'  离起点的最大距离: {span:.3f} m（{len(odom_xy)} 帧）')
        if odom_twist:
            nz = [abs(v) for v in odom_twist if abs(v) > 0.01]
            print(f'  odom 反馈 |vx| 非零帧: {len(nz)} / {len(odom_twist)}'
                  f'（均值 {sum(nz) / len(nz):.3f} m/s）' if nz else
                  f'  odom 反馈 |vx| 恒为 0：{len(odom_twist)} 帧')
        if odom_yaw:
            wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
            span_yaw = max(abs(wrap(y - odom_yaw[0])) for y in odom_yaw)
            print(f'  朝向变化幅度: {span_yaw:.2f} rad')


if __name__ == '__main__':
    main()
