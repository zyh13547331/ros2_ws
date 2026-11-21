# 下行序号“被判旧命令丢弃”的自动恢复
import time
from typing import Optional


class StaleSeqRecovery:
    """下行序号被判旧命令丢弃时的自动恢复。

    固件的重放保护水位是跨会话保留的（详见 down_seq.py）。若此前用过别的客户端
    留下了更高的水位，本客户端的命令会被全部丢弃。

    两种可观测形态（2026-11-21 实测都会出现）：
      A. 底盘停在 DISABLED，但 flags 仍写 LINK_OK
      B. 底盘报 RUN + MOTION_EN、speed 恒为 0（固件记住了上一次的使能状态，
         只是不再接受新命令）。之前只判 A，所以 B 这种「看着一切正常、轮子
         就是不转」的情况永远不会触发恢复——本次现场就是这个。

    本类只管判定与前跳量，不发帧、不碰安全位。
    """

    def __init__(self, seq, logger, step: int = 0x4001,
                 wait_s: float = 2.0, max_attempts: int = 4):
        self.seq = seq        # DownSeq，恢复时直接前跳它
        self.logger = logger  # rclpy logger，用于告警
        # 前跳量取 0x4001（16385）：固件只接受「比水位靠前 32768 以内」的那一半，
        # 前跳 4 次就能覆盖整个 16 位空间（+16385/+32770/+49155/+4），
        # 必然有一次落进接受窗口。
        # 之前用 0x8001 是错的：两次前跳只等于 +2，可能永远落在被拒的那半边。
        self.step = step
        self.wait_s = wait_s
        self.max_attempts = max_attempts
        self.attempts = 0                   # 已前跳次数
        self.since: Optional[float] = None  # 从什么时候开始“被无视”
        self._last_target_at: Optional[float] = None  # 最近一次非零目标时刻
        self.gave_up = False

    # 每个上行帧调用一次
    def observe(self, commanding: bool, chassis_state: int,
                motion_enabled: bool = False,
                target_mmps: int = 0, speed_mmps: int = 0):
        """commanding     : 是否正在请求运动（SafetyManager.enable_）
        chassis_state  : 底盘上报状态，见 x5_protocol.STATE_NAMES
        motion_enabled : 上行 flags 是否带 FLAG_MOTION_EN
        target_mmps    : 本机当前下发的目标轮速（左右取绝对值大的）
        speed_mmps     : 底盘上报的实际轮速（左右取绝对值大的）
        """
        if not commanding:
            self._reset()
            return

        now = time.monotonic()
        if chassis_state == 2:      # RUN
            if speed_mmps > 0:
                if self.attempts:
                    self.logger.info('底盘已恢复响应，下行序号恢复正常')
                self._reset()
                return
            if target_mmps >= 50:
                # 固件不采纳命令时 MOTION_EN 仍是旧值，所以判定不看它
                self._last_target_at = now
            # 只有“最近确实还在下发非零目标”才算卡住。
            # 不能要求每帧目标都非零：底盘不受控超过 0.3s 时上层会撤销速度意图
            # （velocity_intent.observe_motion_allowed），目标在 250/0 之间来回跳，
            # 逐帧判零会让计时永远起不来。
            if (self._last_target_at is None
                    or now - self._last_target_at > 1.0):
                self._reset()
                return
            if self.since is None:
                self.since = now
                return
            if now - self.since >= self.wait_s:
                extra = '' if motion_enabled else '（且无 MOTION_EN）'
                self._jump(f'底盘报 RUN 但轮速恒为 0{extra}')
            return

        if chassis_state != 1:  # DISABLED 以外（ESTOP/OBSTACLE/FAULT/LINK_LOST…）不是序号问题
            self._reset()
            return

        # 形态 A：正在发使能但底盘一直停在 DISABLED
        if self.since is None:
            self.since = now
            return
        if now - self.since >= self.wait_s:
            self._jump('底盘一直停在 DISABLED')

    # ---- 内部 ----
    def _jump(self, why: str):
        if self.attempts >= self.max_attempts:
            if not self.gave_up:
                self.gave_up = True  # 只报一次
                self.logger.error(
                    f'{why}，已前跳序号 {self.attempts} 次仍未恢复：'
                    f'请确认固件是否还有其它前置条件，或把序号文件播种到高于'
                    f'上一个客户端的序号（见 down_seq.py）')
            return
        self.attempts += 1
        self.since = time.monotonic()  # 重新计时，给前跳后的命令留出被接受的时间
        seq = self.seq.advance(self.step)
        self.logger.warn(
            f'{why}（第 {self.attempts}/{self.max_attempts} 次恢复）：'
            f'怀疑下行序号被判旧命令丢弃，序号前跳 {self.step} -> {seq}')

    # 底盘状态正常（或没在请求运动）时清空状态
    def _reset(self):
        self.since = None
        self._last_target_at = None
        self.attempts = 0
        self.gave_up = False
