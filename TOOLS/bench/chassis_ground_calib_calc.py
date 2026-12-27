#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用 chunk 记录下来的 /tmp/ground_calib_last.json 计算落地标定系数。

车已经走完并量好距离时用这个，不必再让车走一次。

用法：
  python3 chassis_ground_calib_calc.py --real 1.42
"""
import argparse
import json


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--real', type=float, required=True,
                    help='实测地面直线距离 (m)')
    ap.add_argument('--json', default='/tmp/ground_calib_last.json')
    args = ap.parse_args()

    try:
        with open(args.json) as f:
            d = json.load(f)
    except OSError as exc:
        print(f'读不到 {args.json}：{exc}')
        print('先跑 chassis_ground_record.py 记录一次')
        return 1

    odom_dist = float(d['odom_dist_m'])
    cpr = float(d.get('counts_per_rev', 3120.0))
    if args.real <= 0:
        print('--real 必须 > 0')
        return 1

    ratio = odom_dist / args.real
    print(f'odom 位移: {odom_dist:.3f} m')
    print(f'实测距离: {args.real:.3f} m')
    print(f'ratio = odom / 实际 = {ratio:.4f}')
    print(f'建议 WHEEL_COUNTS_PER_REV = {cpr:.0f} × {ratio:.4f} '
          f'= {cpr * ratio:.1f}')
    print(f'（偏差 {abs(ratio - 1) * 100:.2f}%）')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
