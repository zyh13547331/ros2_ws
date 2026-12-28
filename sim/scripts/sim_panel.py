#!/usr/bin/env python3
"""在仿真里原样启动板端 Web 控制台（TOOLS/web/panel.py）。

只做三件事：
  1) 把 sim/vendor 加入 sys.path（提供最小 paho.mqtt 兼容层）
  2) 补上仿真默认参数（broker/device/probe/端口）
  3) runpy.run_path 执行板端 panel.py，不改 TOOLS/ 下任何文件
"""
import os
import runpy
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SIM_ROOT = os.path.dirname(HERE)
REPO_ROOT = os.path.dirname(SIM_ROOT)
PANEL = os.path.join(REPO_ROOT, 'TOOLS', 'web', 'panel.py')

DEFAULTS = [
    '--broker', '127.0.0.1',
    '--broker-port', '1883',
    '--device', 'cerberus_01',
    '--prefix', 'cerberus',
    '--probe', 'http://127.0.0.1:8095',
    '--port', '8080',
]


def main():
    if not os.path.isfile(PANEL):
        sys.stderr.write(f'sim_panel: 找不到板端面板 {PANEL}\n')
        return 2
    vendor = os.path.join(SIM_ROOT, 'vendor')
    if vendor not in sys.path:
        sys.path.insert(0, vendor)
    # panel 内部用 urllib 访问本机探针/视频，避免被 http_proxy 劫持到 127.0.0.1
    for key in ('no_proxy', 'NO_PROXY'):
        cur = os.environ.get(key, '')
        parts = [x.strip() for x in cur.split(',') if x.strip()]
        changed = False
        for host in ('127.0.0.1', 'localhost'):
            if host not in parts:
                parts.append(host)
                changed = True
        if changed or not cur:
            os.environ[key] = ','.join(parts)
    sys.argv = [PANEL] + DEFAULTS + sys.argv[1:]
    runpy.run_path(PANEL, run_name='__main__')
    return 0


if __name__ == '__main__':
    sys.exit(main())
