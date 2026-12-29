#!/usr/bin/env python3
"""sim/scripts/run_demo.py —— 仿真一键启动（Python 版）

用法：
  python3 sim/scripts/run_demo.py              # 全链路 + Gazebo GUI + 网页控制台
  python3 sim/scripts/run_demo.py --rviz       # 全链路 + RViz2 建图显示
  python3 sim/scripts/run_demo.py --mapping    # 只起 Gazebo + SLAM + RViz2 建图
  python3 sim/scripts/run_demo.py --no-gui     # 不开 Gazebo 窗口
  python3 sim/scripts/run_demo.py --no-browser # 不自动打开浏览器
  python3 sim/scripts/run_demo.py --no-rviz    # 不启动 RViz2

按 Ctrl+C 自动停止并清理全部仿真进程。
"""

import argparse
import os
import shutil
import signal
import subprocess
import sys
import time
import urllib.request

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
SIM = os.path.join(ROOT, 'sim')
LOG_DIR = os.path.join(SIM, 'logs')
CLEANUP = os.path.join(SIM, 'scripts', 'cleanup_sim.sh')


def sourced_env():
    """在 bash 里 source ROS + 两个 install 后导出环境，供 Python 子进程复用。"""
    script = (
        "set +u; "
        "source /opt/ros/humble/setup.bash >/dev/null 2>&1; "
        "source build/native/install/setup.bash >/dev/null 2>&1; "
        "source build/sim/install/setup.bash >/dev/null 2>&1; "
        "export ROS_DOMAIN_ID=\"${ROS_DOMAIN_ID:-0}\"; "
        "python3 -c 'import os,sys; "
        "sys.stdout.buffer.write(b\"\\0\".join("
        "(k+\"=\"+v).encode() for k,v in os.environ.items()))'"
    )
    raw = subprocess.check_output(['bash', '-c', script], cwd=ROOT)
    env = {}
    for item in raw.split(b'\0'):
        if not item or b'=' not in item:
            continue
        k, v = item.split(b'=', 1)
        env[k.decode('utf-8', 'surrogateescape')] = v.decode('utf-8', 'surrogateescape')
    return env


def open_browser(url):
    try:
        cmd = '/mnt/c/Windows/System32/cmd.exe'
        if os.path.exists(cmd):
            subprocess.Popen([cmd, '/c', 'start', '', url], cwd='/mnt/c',
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        elif shutil.which('xdg-open'):
            subprocess.Popen(['xdg-open', url],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception:
        pass


def url_ready(url, timeout=0.5):
    try:
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        opener.open(url, timeout=timeout).read()
        return True
    except Exception:
        return False


def main():
    ap = argparse.ArgumentParser(description='Cerberus 仿真一键启动')
    ap.add_argument('--no-gui', action='store_true', help='不开 Gazebo 窗口')
    ap.add_argument('--rviz', action='store_true', help='全链路模式额外启动 RViz2')
    ap.add_argument('--no-rviz', action='store_true', help='不启动 RViz2')
    ap.add_argument('--mapping', action='store_true',
                    help='只启动 Gazebo + SLAM + RViz2（不启动 Nav2/网页/全链路）')
    ap.add_argument('--no-browser', action='store_true', help='不自动打开浏览器')
    ap.add_argument('--explore', action='store_true',
                    help='全链路模式启动 /map 与导航后预启动自主探索（frontier_explorer），'
                         '并在网页「建图」页显示探索进度（也可在网页里勾选自主探索启停）')
    args = ap.parse_args()

    if args.mapping:
        use_rviz = not args.no_rviz
        gui = 'false' if args.no_gui else 'true'
        launch_log = os.path.join(LOG_DIR, 'mapping_launch.log')
        launch_argv = [
            'ros2', 'launch', 'cerberus_sim', 'sim.launch.py',
            f'gui:={gui}', 'use_slam:=true', 'use_nav:=false',
            f'rviz:={"true" if use_rviz else "false"}',
        ]
        panel_url = None
    else:
        use_rviz = args.rviz and not args.no_rviz
        gui = 'false' if args.no_gui else 'true'
        launch_log = os.path.join(LOG_DIR, 'demo_launch.log')
        launch_argv = [
            'ros2', 'launch', 'cerberus_sim', 'full.launch.py',
            f'gui:={gui}', f'rviz:={"true" if use_rviz else "false"}',
            f'use_explore:={"true" if args.explore else "false"}',
            f'ws_dir:={ROOT}',
        ]
        panel_url = 'http://127.0.0.1:8080/'

    os.makedirs(LOG_DIR, exist_ok=True)
    procs = []

    def cleanup():
        print('\n[run_demo] 正在停止仿真并清理…', flush=True)
        for p in procs:
            try:
                if p.poll() is None:
                    os.killpg(p.pid, signal.SIGTERM)
            except Exception:
                pass
        time.sleep(1.0)
        for p in procs:
            try:
                if p.poll() is None:
                    os.killpg(p.pid, signal.SIGKILL)
            except Exception:
                pass
        if os.path.exists(CLEANUP):
            subprocess.run(['bash', CLEANUP], stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL)
        print('[run_demo] 已停止并清理', flush=True)

    def handle_signal(signum, frame):
        cleanup()
        sys.exit(0)

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    print('[run_demo] 清理旧进程…', flush=True)
    if os.path.exists(CLEANUP):
        subprocess.run(['bash', CLEANUP], stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL)
    env = sourced_env()

    if args.mapping:
        print(f'[run_demo] 启动 Gazebo + SLAM + RViz(gui={gui}, rviz={use_rviz})，'
              f'日志：{launch_log}', flush=True)
    else:
        print(f'[run_demo] 启动 Gazebo + 全链路(gui={gui}, rviz={use_rviz})，'
              f'日志：{launch_log}', flush=True)
    logf = open(launch_log, 'w')
    launch = subprocess.Popen(launch_argv, cwd=ROOT, env=env, stdout=logf,
                              stderr=subprocess.STDOUT, start_new_session=True)
    procs.append(launch)

    if not args.mapping:
        panel_log = open(os.path.join(LOG_DIR, 'sim_panel.log'), 'w')
        print('[run_demo] 启动板端 Web 控制台（8080）', flush=True)
        panel = subprocess.Popen(
            ['/usr/bin/python3', os.path.join(SIM, 'scripts', 'sim_panel.py')],
            cwd=ROOT, env=env, stdout=panel_log, stderr=subprocess.STDOUT,
            start_new_session=True)
        procs.append(panel)

        console_log = open(os.path.join(LOG_DIR, 'sim_console.log'), 'w')
        print('[run_demo] 启动新手网页控制台（8765）', flush=True)
        console = subprocess.Popen(
            ['/usr/bin/python3', os.path.join(SIM, 'scripts', 'sim_console.py')],
            cwd=ROOT, env=env, stdout=console_log, stderr=subprocess.STDOUT,
            start_new_session=True)
        procs.append(console)

        for _ in range(40):
            if url_ready(panel_url):
                break
            time.sleep(0.5)
        for _ in range(20):
            if url_ready('http://127.0.0.1:8765/api/state'):
                break
            time.sleep(0.5)
        if not args.no_browser:
            open_browser(panel_url)

    print('[run_demo] 已启动，按 Ctrl+C 停止', flush=True)
    try:
        rc = launch.wait()
        print(f'[run_demo] launch 已退出（rc={rc}）', flush=True)
    finally:
        cleanup()


if __name__ == '__main__':
    main()
