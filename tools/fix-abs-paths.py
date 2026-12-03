#!/usr/bin/env python3
"""修补 sysroot 里 ROS 导出文件中的板子绝对路径。

ROS 在板子上编译时把 /usr/lib/aarch64-linux-gnu/libpython3.10.so 这类
绝对路径写死进了 *Export.cmake，交叉链接时会去找主机上不存在的路径。
这里统一改成 sysroot 内的绝对路径。

用法：fix-abs-paths.py <sysroot 路径>
"""
import os
import re
import sys

if len(sys.argv) < 2:
    sys.stderr.write("用法: fix-abs-paths.py <sysroot 路径>\n")
    sys.exit(2)

SYSROOT = os.path.abspath(sys.argv[1])
if not os.path.isdir(SYSROOT):
    sys.stderr.write(f"sysroot 不存在: {SYSROOT}\n")
    sys.exit(2)
TARGETS = ["libpython3.10.so"]
ROOTS = [
    f"{SYSROOT}/opt/ros/humble/share",
    f"{SYSROOT}/root/ros2_ws/install",
]

fixed = 0
for root in ROOTS:
    if not os.path.isdir(root):
        continue
    for dirpath, _, files in os.walk(root):
        for fn in files:
            if not fn.endswith(".cmake"):
                continue
            p = os.path.join(dirpath, fn)
            try:
                txt = open(p, encoding="utf-8", errors="ignore").read()
            except OSError:
                continue
            new = txt
            for t in TARGETS:
                if t not in new:
                    continue
                new = re.sub(
                    rf"[^;&\"\s]*{re.escape(t)}",
                    f"{SYSROOT}/usr/lib/aarch64-linux-gnu/{t}",
                    new,
                )
            if new != txt:
                open(p, "w", encoding="utf-8").write(new)
                fixed += 1

print(f"修正 {fixed} 个 cmake 文件")

# libc.so 是链接脚本，含 /lib/... 绝对路径
libc_so = f"{SYSROOT}/usr/lib/aarch64-linux-gnu/libc.so"
if os.path.isdir(os.path.dirname(libc_so)):
    with open(libc_so, "w", encoding="utf-8") as f:
        f.write(
            "OUTPUT_FORMAT(elf64-littleaarch64)\n"
            "GROUP ( /usr/lib/aarch64-linux-gnu/libc.so.6 "
            "/usr/lib/aarch64-linux-gnu/libc_nonshared.a  "
            "AS_NEEDED ( /usr/lib/aarch64-linux-gnu/ld-linux-aarch64.so.1 ) )\n"
        )

# /lib -> usr/lib（libc.so 脚本引用 /lib/... 时走这条）
liblink = f"{SYSROOT}/lib"
want = "usr/lib"
ok = False
if os.path.islink(liblink):
    ok = os.readlink(liblink) == want
    if not ok:
        os.remove(liblink)
elif os.path.exists(liblink):
    import shutil
    shutil.rmtree(liblink)
if not ok and not os.path.exists(liblink):
    os.symlink(want, liblink)
print("已修补 libc.so 与 /lib 软链")