#!/usr/bin/env python3
"""给 remote_bridge.py 补 _cellular_ip()，并让 telemetry.net 报蜂窝链路。

之所以用脚本改而不是直接编辑：板子源码在 RaiDrive 映射下读出来是空的，
直接编辑会把文件写坏。脚本在板端本机读写，安全。
"""
import pathlib
import re

p = (pathlib.Path.home()
     / 'ros2_ws/src/cerberus_monitor/cerberus_monitor/remote_bridge.py')
s = p.read_text(encoding='utf-8')
orig_len = len(s)

# 1. 替换 net 里的 cellular 一行（原来只看 iface 前缀，wifi 占默认路由时会误报 False）
pat = re.compile(r"[ \t]*'cellular': bool\([^)]*\)\),\n")
new = ("                # 默认出口可能是 wifi；蜂窝链路单独报，"
       "页面能同时看到主出口和 4G 状态\n"
       "                'cellular': bool(_cellular_ip()),\n"
       "                'cellular_ip': _cellular_ip(),\n")
s, n = pat.subn(new, s, count=1)
print(f'cellular 替换: {n} 处')

# 2. 加辅助函数
if 'def _cellular_ip(' not in s:
    helper = (
        'def _cellular_ip():\n'
        '    """蜂窝接口是否已拿到地址（wwan0 = QMI，ppp0 = PPP）。"""\n'
        "    for name in ('wwan0', 'ppp0', 'usb0'):\n"
        '        ip = _read_iface_ip(name)\n'
        '        if ip:\n'
        '            return ip\n'
        '    return None\n'
        '\n'
        '\n'
    )
    idx = s.find('def _read_default_iface(')
    if idx < 0:
        raise SystemExit('找不到 _read_default_iface，放弃')
    s = s[:idx] + helper + s[idx:]
    print('已插入 _cellular_ip()')

p.write_text(s, encoding='utf-8')
print(f'行数 {orig_len} -> {len(s)} 字节')
