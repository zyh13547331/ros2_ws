#!/usr/bin/env python3
"""对比 Python / C++ 底盘驱动在同一 pty 假底盘上的 CPU 占用。

用法（板上，两个包都已 build）：
  bash -c 'source /opt/ros/humble/setup.bash && source /root/ros2_ws/install/setup.bash
           && python3 -u /root/ros2_ws/TOOLS/bench/chassis_cpu_bench.py'
"""
import os
import pty
import subprocess
import sys
import threading
import time

# x5_protocol.py 只有一份，在仓库根目录（与 rdk_x5_comm.py 同目录）。
# 本文件在 TOOLS/bench/ 下，往上两级才是根；TOOLS/ 下那个副本已删除。
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))))
from x5_protocol import build_up  # noqa: E402

WARMUP = 3.0
SAMPLE = 8.0
RUN = {'stop': False}
TICKS = os.sysconf('SC_CLK_TCK')


def writer(fd):
    seq = 1
    nxt = time.monotonic()
    while not RUN['stop']:
        try:
            os.write(fd, build_up(seq=seq, t_ms=seq * 10, state=2, flags=0x03,
                                  speed_left=200, speed_right=200,
                                  us_left=50, us_center=40, us_right=60,
                                  us_age_10ms=1, batt_mv=11800, batt_pct=88))
        except OSError:
            break
        seq = (seq + 1) & 0xFFFF
        nxt += 0.0096
        dt = nxt - time.monotonic()
        if dt > 0:
            time.sleep(dt)


def drain(fd):
    while not RUN['stop']:
        try:
            os.read(fd, 256)
        except OSError:
            break


def cpu_ticks(pid):
    with open('/proc/%d/stat' % pid) as f:
        parts = f.read().split()
    return int(parts[13]) + int(parts[14])


def find_node_pid(name):
    """ros2 run 会 fork 出真正的节点，按命令行里的 pty 名找它。"""
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        try:
            with open('/proc/%s/cmdline' % entry, 'rb') as f:
                cmd = f.read().decode('utf-8', 'ignore')
        except OSError:
            continue
        if ('port:=' + name) in cmd and 'lib/cerberus_chassis' in cmd:
            return int(entry)
    return None


def bench(pkg, exe, extra=()):
    master, slave = pty.openpty()
    name = os.ttyname(slave)
    proc = subprocess.Popen(
        ['ros2', 'run', pkg, exe, '--ros-args', '-p', 'port:=' + name,
         '-p', 'seq_file:=/tmp/_bench_seq'] + list(extra),
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    RUN['stop'] = False
    threading.Thread(target=writer, args=(master,), daemon=True).start()
    threading.Thread(target=drain, args=(master,), daemon=True).start()
    time.sleep(WARMUP)
    pid = find_node_pid(name)
    if pid is None:
        RUN['stop'] = True
        proc.terminate()
        raise RuntimeError('node process not found')
    t0 = cpu_ticks(pid)
    time.sleep(SAMPLE)
    t1 = cpu_ticks(pid)
    RUN['stop'] = True
    pct = (t1 - t0) / TICKS / SAMPLE * 100.0
    proc.terminate()
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
    os.close(master)
    os.close(slave)
    return pct


def main():
    results = []
    for pkg, exe in (('cerberus_chassis', 'chassis_driver'),
                     ('cerberus_chassis_cpp', 'chassis_driver')):
        try:
            pct = bench(pkg, exe)
            results.append((pkg, pct))
            print('%-24s %6.1f %%CPU (单核占比)' % (pkg, pct), flush=True)
        except Exception as exc:  # noqa: BLE001
            print('%-24s FAILED: %s' % (pkg, exc), flush=True)
    if len(results) == 2:
        py = results[0][1]
        cpp = results[1][1]
        if cpp > 0:
            print('C++ / Python = %.2fx，省约 %.1f 个百分点（%.0f%%）'
                  % (cpp / py, py - cpp, (py - cpp) / py * 100.0))


if __name__ == '__main__':
    sys.exit(main())
