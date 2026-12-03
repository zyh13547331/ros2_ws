#!/usr/bin/env python3
"""校验 JSON / JSONC 文件可解析。

VS Code 的 settings.json / tasks.json 允许 // 与 /* */ 注释（JSONC），
标准 json 模块会直接报错。这里先剥注释再解析。

用法：check-json.py <文件...>
"""
import json
import re
import sys


def strip_jsonc(text: str) -> str:
    """去掉 JSONC 的注释，但要保住字符串内部的 // 与 /* */。"""
    out = []
    i, n = 0, len(text)
    in_str = False
    while i < n:
        c = text[i]
        if in_str:
            out.append(c)
            if c == "\\" and i + 1 < n:      # 转义字符原样带走
                out.append(text[i + 1])
                i += 2
                continue
            if c == '"':
                in_str = False
            i += 1
            continue
        if c == '"':
            in_str = True
            out.append(c)
            i += 1
            continue
        if text.startswith("//", i):
            j = text.find("\n", i)
            i = n if j < 0 else j          # 行注释丢到行尾（保留换行）
            continue
        if text.startswith("/*", i):
            j = text.find("*/", i + 2)
            i = n if j < 0 else j + 2
            continue
        out.append(c)
        i += 1
    return "".join(out)


def check(path: str) -> bool:
    try:
        raw = open(path, encoding="utf-8-sig").read()
    except OSError as e:
        print(f"✗ {path}: 读取失败 {e}")
        return False
    # 先按严格 JSON 试；不通过再按 JSONC 处理
    for loader in (lambda s: json.loads(s), lambda s: json.loads(strip_jsonc(s))):
        try:
            loader(raw)
            return True
        except json.JSONDecodeError:
            continue
    # 两种都失败，给出最终错误
    try:
        json.loads(strip_jsonc(raw))
    except json.JSONDecodeError as e:
        print(f"✗ {path}: JSON 解析失败 line {e.lineno} col {e.colno}: {e.msg}")
        return False
    return True


def main() -> int:
    if len(sys.argv) < 2:
        print("用法: check-json.py <文件...>", file=sys.stderr)
        return 2
    bad = 0
    for p in sys.argv[1:]:
        if check(p):
            print(f"✓ {p}")
        else:
            bad += 1
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())