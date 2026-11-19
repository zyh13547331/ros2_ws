#!/usr/bin/env python3
"""临时脚本：把 src/ 下被 Windows 侧编辑污染成 CRLF 的文本文件转回 LF。

为什么要做：ROS 的 install(PROGRAMS) 只复制字节，而 shebang
`#!/usr/bin/env python3\\r` 会让 ros2 run 报
`/usr/bin/env: 'python3\\r': No such file or directory`。
YAML 容忍 CRLF，但统一成 LF 免得以后再踩。
"""

import pathlib

SUFFIXES = {'.py', '.yaml', '.yml', '.xml', '.msg', '.srv', '.action',
            '.md', '.txt', '.cpp', '.h', '.hpp', '.xacro', '.urdf'}

root = pathlib.Path('/home/HwHiAiUser/ros2_ws/src')
fixed = []
for path in root.rglob('*'):
    if not path.is_file() or path.suffix not in SUFFIXES:
        continue
    if '.git' in path.parts or '__pycache__' in path.parts:
        continue
    data = path.read_bytes()
    if b'\r\n' not in data:
        continue
    path.write_bytes(data.replace(b'\r\n', b'\n'))
    fixed.append(str(path.relative_to(root)))

print('converted %d files' % len(fixed))
for name in fixed:
    print('  ' + name)
