#!/usr/bin/env python3
"""保存同一时刻的 SLAM 栅格地图和 posegraph。"""

import argparse
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid


MAPS_DIR = os.path.expanduser('~/ros2_ws/src/cerberus_mapping/maps')


def resolve_prefix(arg):
    """把参数解析成不带扩展名的绝对前缀。"""
    if not arg:
        return os.path.join(MAPS_DIR, 'room_' + time.strftime('%m%d_%H%M'))
    if arg.startswith('~'):
        return os.path.expanduser(arg)
    if os.path.isabs(arg):
        return arg
    return os.path.join(MAPS_DIR, arg)


def main():
    ap = argparse.ArgumentParser(
        description='保存 slam_toolbox 的地图（posegraph + pgm/yaml）')
    ap.add_argument('prefix', nargs='?', default='',
                    help='文件名前缀，不带扩展名；留空则按时间戳生成')
    ap.add_argument('--map-timeout', type=float, default=90.0,
                    help='/map 等待超时秒数（默认 90，板子慢时够用）')
    ap.add_argument('--serialize-timeout', type=float, default=180.0,
                    help='序列化位姿图超时秒数（默认 180）')
    args = ap.parse_args()

    prefix = resolve_prefix(args.prefix)
    out_dir = os.path.dirname(prefix) or '.'
    os.makedirs(out_dir, exist_ok=True)

    rclpy.init()
    node = Node('save_map')

    # Match slam_toolbox's latched /map QoS so the latest map is received.
    qos = QoSProfile(depth=1,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    got = []
    node.create_subscription(OccupancyGrid, '/map', lambda m: got.append(m), qos)

    print('[*] 等待 /map ...', flush=True)
    t0 = time.time()
    while not got and time.time() - t0 < args.map_timeout:
        rclpy.spin_once(node, timeout_sec=0.5)
    if not got:
        print('[!] %.0fs 内没收到 /map。slam_toolbox 在跑吗？' % args.map_timeout,
              flush=True)
        rclpy.shutdown()
        return 1

    grid = got[-1]
    w, h, res = grid.info.width, grid.info.height, grid.info.resolution
    data = np.asarray(grid.data, dtype=np.int16).reshape(h, w)
    n_free = int((data == 0).sum())
    n_occ = int((data == 100).sum())
    n_unk = int((data < 0).sum())
    print('[*] 地图 %dx%d res=%.3f origin=(%.2f, %.2f)'
          % (w, h, res, grid.info.origin.position.x,
             grid.info.origin.position.y), flush=True)
    print('    free=%d occupied=%d unknown=%d' % (n_free, n_occ, n_unk),
          flush=True)
    if n_unk > 0.9 * w * h:
        print('[!] 未知格占 %.0f%%，这张图基本是空的。'
              '确认 slam 正在正常出图，或者车压根没动。'
              % (100.0 * n_unk / (w * h)), flush=True)

    # Serialize after taking the map snapshot so both outputs describe one state.
    pg_ok = False
    try:
        from slam_toolbox.srv import SerializePoseGraph
    except ImportError:
        print('[!] 找不到 slam_toolbox 的服务定义，跳过位姿图', flush=True)
    else:
        cli = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        print('[*] 序列化位姿图 -> %s.posegraph / .data' % prefix, flush=True)
        if not cli.wait_for_service(timeout_sec=30.0):
            print('[!] /slam_toolbox/serialize_map 不可用'
                  '（当前不是 slam_toolbox 建图模式？）', flush=True)
        else:
            req = SerializePoseGraph.Request()
            req.filename = prefix
            fut = cli.call_async(req)
            t0 = time.time()
            while not fut.done() and time.time() - t0 < args.serialize_timeout:
                rclpy.spin_once(node, timeout_sec=0.5)
            if fut.done() and fut.result().result == 0:
                pg_ok = True
                print('[+] posegraph OK（%.1fs）' % (time.time() - t0), flush=True)
            else:
                print('[!] 位姿图序列化失败：%s。栅格图仍会保存，'
                      '但定位模式用不了这个房间。'
                      % ('超时 %.0fs' % args.serialize_timeout
                         if not fut.done() else '写文件失败'), flush=True)

    # Match map_saver thresholds and image orientation.
    #
    # 【CF-2】原写法 img[data <= 25] = 254 把未知格 (-1) 也写成了自由 (254)，
    # 未探索区域在 Nav2 里变成可通行自由区（可能穿墙/规划到未探索区）。
    # 正确三值映射：未知(-1) -> 205（三值图 "unknown"），
    #                0..25   -> 254（free），>=65 -> 0（occupied）。
    # 另：free_thresh 0.25 时，205/255=0.804 的占据概率在 trinary 模式下
    # 会因 >free_thresh 被判 free（灰度 205 是常见 "unknown" 值），
    # 因此 yaml 里 free_thresh 改为 0.15（0.804 仍远大于它 → 判 unknown/occupied），
    # 与 occupied_thresh=0.65 配合使 205→未知、254→自由、0→占据三值正确。
    img = np.full((h, w), 205, dtype=np.uint8)
    img[(data >= 0) & (data <= 25)] = 254
    img[data >= 65] = 0
    img = np.flipud(img)

    pgm_path = prefix + '.pgm'
    yaml_path = prefix + '.yaml'
    with open(pgm_path, 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (w, h))
        f.write(img.tobytes())
    with open(yaml_path, 'w') as f:
        f.write('image: %s.pgm\n' % os.path.basename(prefix))
        f.write('resolution: %f\n' % res)
        f.write('origin: [%f, %f, 0.000000]\n'
                % (grid.info.origin.position.x, grid.info.origin.position.y))
        f.write('negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.15\n')
    print('[+] 栅格图 OK -> %s' % pgm_path, flush=True)

    rclpy.shutdown()

    print('', flush=True)
    print('[*] 完成，前缀: %s' % prefix, flush=True)
    print('    %s.pgm  %s.yaml%s'
          % (os.path.basename(prefix), os.path.basename(prefix),
             '  %s.posegraph  %s.data' % (os.path.basename(prefix),
                                          os.path.basename(prefix))
             if pg_ok else '   ⚠ 没有 posegraph'), flush=True)
    if pg_ok:
        print('    定位启动: ros2 launch cerberus_bringup_cpp bringup.launch.py '
              'slam_map:=%s' % prefix, flush=True)
    return 0 if pg_ok else 2


if __name__ == '__main__':
    sys.exit(main())
