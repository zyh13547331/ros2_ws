# 安全位管理
import threading

from cerberus_chassis.x5_protocol import (
    CMD_ENABLE, CMD_CLEAR_ESTOP, CMD_CLEAR_FAULT, CMD_ESTOP_LATCH
)


class SafetyManager:
    """维护下行 flags：使能位、急停锁存，以及一次性命令位（清急停/清故障）。"""

    def __init__(self):
        self.lock_ = threading.Lock()
        self.enable_ = False
        self.estop_latched_ = False  # 急停锁存：未显式解除前拒绝重新使能
        self.pending_flags_ = 0     # 一次性命令位，发送后清零

    # 置/清使能位。急停锁存期间拒绝置位，否则会同时发出 ENABLE 与 ESTOP_LATCH，语义矛盾
    def set_enable(self, enable: bool):
        with self.lock_:
            if enable and self.estop_latched_:
                return
            self.enable_ = enable

    # 急停：请求锁存并立即撤销使能
    def estop(self):
        with self.lock_:
            self.pending_flags_ |= CMD_ESTOP_LATCH
            self.estop_latched_ = True
            self.enable_ = False

    # 解除急停锁存。解除后不会自动使能，需要新的 cmd_vel
    def clear_estop(self):
        with self.lock_:
            self.pending_flags_ |= CMD_CLEAR_ESTOP
            self.estop_latched_ = False

    # 请求清除底盘锁存故障
    def clear_fault(self):
        with self.lock_:
            self.pending_flags_ |= CMD_CLEAR_FAULT

    # 组装本帧要下发的 flags，并清掉一次性命令位
    def build_flags(self) -> int:
        with self.lock_:
            flags = (CMD_ENABLE if self.enable_ else 0) | self.pending_flags_
            self.pending_flags_ = 0
            return flags

    # 当前是否已请求使能
    def is_enabled(self) -> bool:
        with self.lock_:
            return self.enable_

    # 当前是否处于急停锁存（锁存期间需先 clear_estop 才能再动）
    def is_estop_latched(self) -> bool:
        with self.lock_:
            return self.estop_latched_
