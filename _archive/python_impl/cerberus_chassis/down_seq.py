# 下行命令序号（跨会话单调递增）
import os
import time
from typing import Optional


class DownSeq:
    """下行命令序号，保证跨会话单调递增。

    固件对下行命令做重放保护，只接受比“上次见过的最大值”更靠前的序号，
    且该检查跨会话有效，客户端重启不会让固件忘记。若客户端重新从 0 计数，
    新会话的命令会被全部当旧命令丢弃（现象：底盘一直停在 DISABLED、不动）。
    因此序号需要落盘，并在启动时额外预留 jump 帧。
    """

    JUMP = 2000             # 启动时相对上次落盘值的预留量（帧）
    SAVE_INTERVAL_S = 10.0  # 运行中每隔多少秒落盘一次序号

    def __init__(self, path: Optional[str] = None, jump: int = JUMP):
        self.path = path
        self.jump = jump
        self.value = 0
        self.persist_error: Optional[str] = None  # 落盘失败原因，交给上层告警
        self._last_save = time.monotonic()
        if self.path is None:
            # 不给路径=纯内存计数，仅用于离线测试；正式使用务必给路径，
            # 否则固件重放保护会在每次重启后把命令全部丢掉
            return
        self.value = (self._load() + self.jump) & 0xFFFF
        self.save()  # 启动立刻落盘，避免刚预留完就崩溃

    # 取下一个待发送的序号（0..65535 回绕），并按需落盘
    def next(self) -> int:
        self.value = (self.value + 1) & 0xFFFF
        self._save_periodically()
        return self.value

    # 序号前跳 delta 并立刻落盘，用于从“命令被判旧命令丢弃”中恢复（见 seq_recovery.py）
    def advance(self, delta: int) -> int:
        self.value = (self.value + delta) & 0xFFFF
        self.save()
        return self.value

    # 强制落盘
    def save(self):
        if self.path is None:
            return
        try:
            parent = os.path.dirname(os.path.abspath(self.path))
            os.makedirs(parent, exist_ok=True)  # 目录可能还不存在
            tmp = self.path + '.tmp'
            with open(tmp, 'w', encoding='ascii') as f:
                f.write(str(self.value & 0xFFFF))
            os.replace(tmp, self.path)  # 原子替换，避免掉电时留下半个文件
            self.persist_error = None
        except OSError as e:
            self.persist_error = str(e)

    def _load(self) -> int:
        try:
            with open(self.path, 'r', encoding='ascii') as f:
                return int(f.read().strip()) & 0xFFFF
        except (OSError, ValueError):
            return 0  # 文件不存在或内容损坏，都当作“没跑过”，靠 jump 拉开距离

    def _save_periodically(self):
        now = time.monotonic()
        if now - self._last_save >= self.SAVE_INTERVAL_S:
            self._last_save = now
            self.save()
