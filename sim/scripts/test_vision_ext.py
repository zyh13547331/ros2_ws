#!/usr/bin/env python3
"""Task 4: 在 sim 包内只读编译真实 byte_tracker_node / semantic_projection_node。"""
import os
import subprocess
import sys

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
INSTALL = os.path.abspath(os.path.join(SIM_ROOT, '..', 'build', 'sim', 'install'))

FAILS = []


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name + ((' | ' + str(detail)) if detail != '' else ''), flush=True)
    if not ok:
        FAILS.append(name)


def main():
    for exe in ('byte_tracker_node', 'semantic_projection_node'):
        path = os.path.join(INSTALL, 'lib', 'cerberus_sim_vision_ext', exe)
        check(f'{exe}_installed', os.path.isfile(path) and os.access(path, os.X_OK), path)
        if not (os.path.isfile(path) and os.access(path, os.X_OK)):
            continue
        try:
            r = subprocess.run(['timeout', '4', 'ros2', 'run', 'cerberus_sim_vision_ext', exe],
                               capture_output=True, text=True, timeout=15)
            out = (r.stdout or '') + (r.stderr or '')
            bad = ('error while loading shared libraries' in out
                   or 'symbol lookup error' in out
                   or 'Segmentation fault' in out
                   or 'terminate called' in out)
            check(f'{exe}_starts', (r.returncode in (0, 124)) and not bad,
                  (r.returncode, out[-400:]))
        except Exception as exc:
            check(f'{exe}_starts', False, repr(exc))
        subprocess.run(['bash', os.path.join(SIM_ROOT, 'scripts', 'cleanup_sim.sh')],
                       capture_output=True)
    if FAILS:
        print('RESULT: FAIL ->', ', '.join(FAILS))
        return 1
    print('RESULT: PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
