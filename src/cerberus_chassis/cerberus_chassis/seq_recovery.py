# 下行序号“被判旧命令丢弃”的自动恢复
import time
from typing import Optional


class StaleSeqRecovery:
    """下行序号被判旧命令丢弃时的自动恢复。

    固件的重放保护水位是跨会话保留的（详见 down_seq.py）。若此前用过别的客户端
    留下了更高的水位，本客户端的命令会被全部丢弃：链路与各传感器数据都正常，
    但底盘一直停在 DISABLED 且无任何报错。

    判定条件：正在请求使能，而底盘 state 持续 wait_s 保持 DISABLED。
    本类只管判定与前跳量，不发帧、不碰安全位。
    """

    def __init__(self, seq, logger, step: int = 0x8001,
                 wait_s: float = 2.0, max_attempts: int = 4):
        self.seq = seq        # DownSeq，恢复时直接前跳它
        self.logger = logger  # rclpy logger，用于告警
        # 前跳量取 0x8001 = 半个序号空间 +1：固件只接受“比水位靠前 32768 以内”的那半边，
        # +1 用于避开序号恰好相等的退化点。所以 1~2 次前跳必然落入接受窗口
        self.step = step
        self.wait_s = wait_s
        self.max_attempts = max_attempts
        self.attempts = 0                   # 已前跳次数
        self.since: Optional[float] = None  # 从什么时候开始“被无视”
        self.gave_up = False

    # 每个上行帧调用一次
    def observe(self, commanding: bool, chassis_state: int):
        """commanding    : 是否正在请求运动（SafetyManager.enable_）
        chassis_state : 底盘上报状态，见 x5_protocol.STATE_NAMES
        """
        if not commanding:
            self._reset()
            return
        if chassis_state == 2:  # 2=RUN，底盘已在响应命令
            if self.attempts:
                self.logger.info('底盘已进入 RUN，下行序号恢复正常')
            self._reset()
            return
        if chassis_state != 1:  # 1=DISABLED 以外（ESTOP/OBSTACLE/FAULT/LINK_LOST…）不是序号问题
            self._reset()
            return
        # 正在发使能但底盘一直停在 DISABLED，典型的“命令被判旧序号丢弃”
        now = time.monotonic()
        if self.since is None:
            self.since = now
            return
        if now - self.since < self.wait_s:
            return  # 还没连续够长，继续观察
        if self.attempts >= self.max_attempts:
            if not self.gave_up:
                self.gave_up = True  # 只报一次
                self.logger.error(
                    f'底盘连续停在 DISABLED，已前跳序号 {self.attempts} 次仍未恢复：'
                    f'请确认固件是否还有其它前置条件，或把序号文件播种到高于'
                    f'上一个客户端的序号（见 down_seq.py）')
            return
        self.attempts += 1
        self.since = now  # 重新计时，给前跳后的命令留出被接受的时间
        seq = self.seq.advance(self.step)
        self.logger.warn(
            f'底盘一直停在 DISABLED（第 {self.attempts}/{self.max_attempts} 次恢复）：'
            f'怀疑下行序号被判旧命令丢弃，序号前跳 {self.step} -> {seq}')

    # 底盘状态正常（或没在请求运动）时清空状态
    def _reset(self):
        self.since = None
        self.attempts = 0
        self.gave_up = False
