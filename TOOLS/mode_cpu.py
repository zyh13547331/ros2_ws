#!/usr/bin/env python3
"""mode_manager Python vs C++ 空转 CPU 对比。

只发心跳、不发速度，测的是「20Hz tick + 1Hz state + 订阅开销」的固定成本。
这才是移植收益的来源：仲裁器逻辑本身很轻，Python 的开销全在解释器和
rclpy 每帧的序列化/回调上。
"""
import os
import subprocess
import sys
import time

PY_LOG = '/tmp/cpu_py.log'
CPP_LOG = '/tmp/cpu_cpp.log'


def cpu_of(pid):
    try:
        with open(f'/proc/{pid}/stat') as f:
            parts = f.read().split()
        # utime(14) + stime(15)，单位 USER_HZ
        return (int(parts[13]) + int(parts[14])) / os.sysconf('SC_CLK_TCK')
    except (FileNotFoundError, IndexError, ProcessLookupError):
        return None


def find_pid(substr):
    """遍历 /proc 自查，不 pgrep：pgrep -f 会匹配到自己的 shell 命令行。"""
    out = []
    for name in os.listdir('/proc'):
        if not name.isdigit():
            continue
        try:
            with open(f'/proc/{name}/cmdline', 'rb') as f:
                cmd = f.read().decode('utf-8', 'replace').replace('\x00', ' ')
        except OSError:
            continue
        if substr in cmd:
            out.append(int(name))
    return out


def measure(starter, marker, secs=20.0):
    proc = starter()
    try:
        # 等节点真正起来
        time.sleep(3.0)
        pid = proc.pid
        c0 = cpu_of(pid)
        if c0 is None:
            return None
        time.sleep(secs)
        c1 = cpu_of(pid)
        if c1 is None:
            return None
        return (c1 - c0) / secs * 100.0
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()


def start_python():
    env = os.environ.copy()
    env['PYTHONPATH'] = '/root/ros2_ws/src/cerberus_task:' + env.get('PYTHONPATH', '')
    return subprocess.Popen(
        [sys.executable, '/root/ros2_ws/src/cerberus_task/cerberus_task/mode_manager.py',
         '--ros-args', '-p', 'initial_mode:=follow',
         '-p', 'auto_vision:=false',
         '-r', '__node:=cpu_mode_manager'],
        env=env, stdout=open(PY_LOG, 'w'), stderr=subprocess.STDOUT)


def start_cpp():
    return subprocess.Popen(
        ['/root/ros2_ws/install/cerberus_task_cpp/lib/cerberus_task_cpp/mode_manager',
         '--ros-args', '-p', 'initial_mode:=follow',
         '-p', 'auto_vision:=false',
         '-r', '__node:=cpu_mode_manager'],
        stdout=open(CPP_LOG, 'w'), stderr=subprocess.STDOUT)


def main():
    print('测 20s 空转 CPU（follow 模式 + 真实源订阅，无外部速度输入）')
    py = measure(start_python, 'py')
    cpp = measure(start_cpp, 'cpp')
    print(f'  Python: {"n/a" if py is None else f"{py:.2f}%"}')
    print(f'  C++   : {"n/a" if cpp is None else f"{cpp:.2f}%"}')
    if py and cpp:
        print(f'  降低   : {py - cpp:.2f} 个百分点（{(1 - cpp / py) * 100:.0f}%）')
    return 0


if __name__ == '__main__':
    sys.exit(main())
