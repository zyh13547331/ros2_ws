#!/usr/bin/env python3
"""第二阶段全链路回归：按顺序运行全部 test_*.py 与第一阶段两个用例。

用法（先 source ROS 与 build/native、build/sim 的 setup.bash）：
  python3 sim/scripts/full_regression.py [--only test_a,test_b] [--skip-nav]
结果写到 sim/logs/full_regression_result.json；任一失败返回 1。
"""
import argparse
import json
import os
import subprocess
import sys
import time

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.abspath(os.path.join(SIM_ROOT, '..'))
SCRIPTS_DIR = os.path.join(SIM_ROOT, 'scripts')
LOG_DIR = os.path.join(SIM_ROOT, 'logs')
CLEANUP = os.path.join(SIM_ROOT, 'scripts', 'cleanup_sim.sh')

TESTS = [
    'test_robot_launch_args.py',
    'test_apartment_world.py',
    'test_robot_appearance.py',
    'test_camera_bridge.py',
    'test_full_task_smoke.py',
    'test_vision_ext.py',
    'test_detector.py',
    'test_follow_chain.py',
    'test_mock_cloud_server.py',
    'test_voice_cloud.py',
    'test_video_relay.py',
    'test_mini_mqtt_broker.py',
    'test_remote_mqtt.py',
    'test_paho_shim.py',
    'test_sim_panel.py',
    'test_probe_http.py',
    'test_firmware_model.py',
    'test_chassis_closed_loop.py',
    'sim_smoke.py',
    'sim_nav_test.py',
]


def cleanup():
    subprocess.run(['bash', CLEANUP], capture_output=True)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--only', default='', help='逗号分隔的测试文件名/文件名 stem')
    ap.add_argument('--skip-nav', action='store_true', help='跳过 sim_nav_test.py')
    args = ap.parse_args(argv)

    selected = list(TESTS)
    if args.skip_nav:
        selected = [t for t in selected if t != 'sim_nav_test.py']
    if args.only.strip():
        wanted = [x.strip() for x in args.only.split(',') if x.strip()]
        stems = {os.path.splitext(t)[0] for t in TESTS}
        unknown = [w for w in wanted
                   if w not in stems and w not in TESTS]
        if unknown:
            print(f'ERROR: --only 含未知用例: {", ".join(unknown)}', flush=True)
            return 2
        selected = [t for t in selected
                    if os.path.splitext(t)[0] in wanted or t in wanted]
    if not selected:
        print('ERROR: 没有选中任何用例', flush=True)
        return 2

    os.makedirs(LOG_DIR, exist_ok=True)
    env = os.environ.copy()
    env.setdefault('ROS_DOMAIN_ID', '0')
    results = []
    t_all = time.monotonic()
    for name in selected:
        path = os.path.join(SCRIPTS_DIR, name)
        timeout = 300 if name == 'sim_nav_test.py' else 240
        cleanup()
        t0 = time.monotonic()
        status = 'PASS'
        rc = None
        out = ''
        err = ''
        timed_out = False
        try:
            p = subprocess.run([sys.executable, path], cwd=REPO_ROOT, env=env,
                               capture_output=True, text=True, timeout=timeout)
            rc = p.returncode
            out = p.stdout or ''
            err = p.stderr or ''
            if rc != 0:
                status = 'FAIL'
        except subprocess.TimeoutExpired as exc:
            timed_out = True
            status = 'FAIL'
            out = (exc.stdout or '') if isinstance(exc.stdout, str) else (exc.stdout or b'').decode('utf-8', 'replace')
            err = (exc.stderr or '') if isinstance(exc.stderr, str) else (exc.stderr or b'').decode('utf-8', 'replace')
        except Exception as exc:
            status = 'FAIL'
            err = repr(exc)
        cleanup()
        elapsed = round(time.monotonic() - t0, 2)
        entry = {
            'name': name,
            'status': status,
            'returncode': rc,
            'elapsed_s': elapsed,
            'timeout': timeout,
            'timed_out': timed_out,
        }
        results.append(entry)
        print(f'[{status}] {name} ({elapsed}s)', flush=True)
        if status != 'PASS':
            tail_out = '\n'.join(out.splitlines()[-20:])
            tail_err = '\n'.join(err.splitlines()[-20:])
            if tail_out.strip():
                print(tail_out, flush=True)
            if tail_err.strip():
                print(tail_err, flush=True)

    fails = [r['name'] for r in results if r['status'] != 'PASS']
    payload = {
        'total': len(results),
        'failed': fails,
        'elapsed_s': round(time.monotonic() - t_all, 2),
        'results': results,
    }
    out_path = os.path.join(LOG_DIR, 'full_regression_result.json')
    with open(out_path, 'w', encoding='utf-8') as f:
        json.dump(payload, f, ensure_ascii=False, indent=2)
    print(f'SUMMARY: {len(results) - len(fails)}/{len(results)} PASS'
          + (f', FAIL: {", ".join(fails)}' if fails else ''), flush=True)
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
