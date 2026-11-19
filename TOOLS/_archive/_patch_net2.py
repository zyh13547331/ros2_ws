#!/usr/bin/env python3
"""修正版：按行替换 net 里的 cellular 字段（正则对嵌套括号处理不好）。"""
import pathlib

p = (pathlib.Path.home()
     / 'ros2_ws/src/cerberus_monitor/cerberus_monitor/remote_bridge.py')
lines = p.read_text(encoding='utf-8').splitlines(keepends=True)

hits = 0
for i, line in enumerate(lines):
    if "'cellular':" in line and 'iface' in line:
        indent = line[:len(line) - len(line.lstrip())]
        lines[i] = (indent + "'cellular': bool(_cellular_ip()),\n"
                    + indent + "'cellular_ip': _cellular_ip(),\n")
        hits += 1
        break

if not hits:
    raise SystemExit('没找到 cellular 行')

p.write_text(''.join(lines), encoding='utf-8')
print(f'替换 {hits} 处，总行数 {len(lines)}')
