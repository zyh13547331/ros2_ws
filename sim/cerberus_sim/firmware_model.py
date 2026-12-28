# -*- coding: utf-8 -*-
"""虚拟底盘固件行为模型（对应 GD32F407 固件的简化近似，仅仿真用）。

按 x5_protocol 的下行指令/上行遥测语义实现：
  * 只有 CMD_ENABLE 才允许出力；
  * 急停锁存必须由 CMD_ENABLE|CMD_CLEAR_ESTOP 且链路有效解除；
  * 命令 TTL 到期目标归零（减速），链路超时进入 LINK_LOST 并立即零输出；
  * 目标限幅 ±max_wheel_mmps、原地转向按 pivot_scale 减速、加/减速斜坡；
  * 反向保护（编码器仍在转动时不反向驱动）、死区、噪声、odom 比例误差、堵转。

所有参数均为仿真近似，不得用于实车调参。
"""
import dataclasses
import math
import os
import random
import sys
from dataclasses import dataclass
from typing import Optional

# ---- 加载仓库内的 x5_protocol.py（纯编解码，只读复用）----
def _load_x5_protocol():
    try:
        import x5_protocol as mod  # type: ignore
        return mod
    except Exception:
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    cand_dirs = []
    cur = here
    for _ in range(10):
        cand_dirs.append(cur)
        cand_dirs.append(os.path.join(cur, 'TOOLS'))
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent
    cand_dirs.append(os.path.join(os.getcwd(), 'TOOLS'))
    cand_dirs.append(os.getcwd())
    for d in cand_dirs:
        if os.path.isfile(os.path.join(d, 'x5_protocol.py')):
            if d not in sys.path:
                sys.path.insert(0, d)
            import x5_protocol as mod  # type: ignore
            return mod
    raise ImportError('x5_protocol.py not found')


x5 = _load_x5_protocol()
UpFrame = x5.UpFrame
DownCmd = x5.DownCmd
parse_up = x5.parse_up
parse_down = x5.parse_down
build_up = x5.build_up
FrameStreamParser = x5.FrameStreamParser

CMD_ENABLE = x5.CMD_ENABLE
CMD_CLEAR_ESTOP = x5.CMD_CLEAR_ESTOP
CMD_CLEAR_FAULT = x5.CMD_CLEAR_FAULT
CMD_ESTOP_LATCH = x5.CMD_ESTOP_LATCH

FLAG_LINK_OK = x5.FLAG_LINK_OK
FLAG_MOTION_EN = x5.FLAG_MOTION_EN
FLAG_ESTOP = x5.FLAG_ESTOP
FLAG_FAULT = x5.FLAG_FAULT
FLAG_CMD_EXPIRED = x5.FLAG_CMD_EXPIRED

STATE_BOOT = 0
STATE_DISABLED = 1
STATE_RUN = 2
STATE_LINK_LOST = 3
STATE_ESTOP = 4
STATE_FAULT = 7


@dataclass
class FirmwareConfig:
    deadband_mmps: int = 0
    accel_mmps2: int = 500
    decel_mmps2: int = 1000
    pivot_scale: float = 0.5
    max_wheel_mmps: int = 500
    link_timeout_ms: int = 500
    default_ttl_10ms: int = 20
    noise_mmps: float = 0.0
    odom_scale: float = 1.0
    stall_left: bool = False
    stall_right: bool = False


def load_firmware_config(path: str, profile: str = 'ideal') -> FirmwareConfig:
    """从 firmware.yaml 读取一段 profile；缺省字段回落到 FirmwareConfig 默认值。"""
    data = {}
    if path and os.path.isfile(path):
        try:
            import yaml
            with open(path, encoding='utf-8') as f:
                raw = yaml.safe_load(f) or {}
            if isinstance(raw, dict):
                sec = raw.get(profile) or {}
                if isinstance(sec, dict):
                    data = sec
        except Exception:
            data = {}
    fields = {f.name for f in dataclasses.fields(FirmwareConfig)}
    kwargs = {k: v for k, v in data.items() if k in fields}
    return FirmwareConfig(**kwargs)


class FirmwareModel:
    def __init__(self, cfg: Optional[FirmwareConfig] = None, seed: Optional[int] = None):
        self.cfg = cfg or FirmwareConfig()
        self.state = STATE_DISABLED
        self.flags = FLAG_LINK_OK
        self.out_left = 0
        self.out_right = 0
        self.estop_latched = False
        self.fault_code = 0
        self.target_left = 0
        self.target_right = 0
        self._last_cmd_time = None
        self._cmd_expire_time = None
        self._last_cmd = None
        self._clear_estop_pending = False
        self._seq = 0
        self._t0 = None
        self._rng = random.Random(seed)
        self._rx_err_cnt = 0

    # ------------------------------------------------------------------ 下行
    def on_command(self, cmd: DownCmd, now: float) -> None:
        self._last_cmd_time = now
        self._last_cmd = cmd
        ttl_10ms = cmd.ttl_10ms or self.cfg.default_ttl_10ms or 20
        ttl_10ms = max(5, min(100, int(ttl_10ms)))
        self._cmd_expire_time = now + ttl_10ms * 0.01

        if cmd.flags & CMD_ESTOP_LATCH:
            self.estop_latched = True
            self._clear_estop_pending = False
        if cmd.flags & CMD_CLEAR_FAULT:
            self.fault_code = 0
        if (cmd.flags & CMD_CLEAR_ESTOP) and self.estop_latched:
            # 上层驱动常把 CLEAR_ESTOP 单独发一帧（此时尚未使能），
            # 记录待解除并在随后带 ENABLE 的合法帧生效：
            # 即真正解除必须同时满足 CMD_ENABLE|CMD_CLEAR_ESTOP 且链路有效。
            self._clear_estop_pending = True
        if (cmd.flags & CMD_ENABLE) and self._clear_estop_pending:
            if not self._link_expired(now):
                self.estop_latched = False
                self._clear_estop_pending = False

        if cmd.flags & CMD_ENABLE:
            self.target_left = int(cmd.target_left)
            self.target_right = int(cmd.target_right)
        else:
            self.target_left = 0
            self.target_right = 0

    def _link_expired(self, now: float) -> bool:
        if self._last_cmd_time is None:
            return True
        return (now - self._last_cmd_time) * 1000.0 > self.cfg.link_timeout_ms

    def _cmd_expired(self, now: float) -> bool:
        if self._cmd_expire_time is None:
            return True
        return now > self._cmd_expire_time

    # ------------------------------------------------------------------ 斜坡
    def _ramp_wheel(self, out: float, target: float, dt: float) -> float:
        if dt <= 0:
            return out
        if abs(target) > abs(out):
            rate = float(self.cfg.accel_mmps2)
        else:
            rate = float(self.cfg.decel_mmps2)
        max_step = rate * dt
        delta = target - out
        if abs(delta) <= max_step:
            return target
        return out + math.copysign(max_step, delta)

    def _effective_target(self, target: int, enc: float, out: float) -> float:
        lim = float(self.cfg.max_wheel_mmps)
        t = max(-lim, min(lim, float(target)))
        # 原地转向：左右目标异号
        if self.target_left * self.target_right < 0:
            t *= float(self.cfg.pivot_scale)
        # 反向保护：编码器仍在朝目标相反方向转（>5mm/s）时不反向驱动
        if abs(enc) > 5.0 and t * enc < 0.0:
            t = 0.0
        # 死区
        if abs(t) < float(self.cfg.deadband_mmps):
            t = 0.0
        return t

    # ------------------------------------------------------------------ 步进
    def step(self, dt: float, now: float, enc_left: float, enc_right: float,
             yaw_deg: float = 0.0, batt_mv: int = 11800,
             batt_pct: int = 85) -> UpFrame:
        if self._t0 is None:
            self._t0 = now
        link_expired = self._link_expired(now)
        cmd_expired = self._cmd_expired(now)
        enabled = bool(self._last_cmd is not None and (self._last_cmd.flags & CMD_ENABLE))

        # 状态机（优先级：ESTOP > LINK_LOST/FAULT > DISABLED > RUN）
        if self.estop_latched:
            self.state = STATE_ESTOP
            self.flags = FLAG_LINK_OK | FLAG_ESTOP
            self.out_left = 0
            self.out_right = 0
        elif link_expired:
            self.state = STATE_LINK_LOST
            self.flags = 0
            self.out_left = 0
            self.out_right = 0
        elif self.fault_code != 0:
            self.state = STATE_FAULT
            self.flags = FLAG_LINK_OK | FLAG_FAULT
            self.out_left = 0
            self.out_right = 0
        elif not enabled:
            self.state = STATE_DISABLED
            self.flags = FLAG_LINK_OK
            self.out_left = 0
            self.out_right = 0
        else:
            self.state = STATE_RUN
            self.flags = FLAG_LINK_OK | FLAG_MOTION_EN
            if cmd_expired:
                self.flags |= FLAG_CMD_EXPIRED
                tl, tr = 0, 0
            else:
                tl, tr = self.target_left, self.target_right
            eff_l = self._effective_target(tl, enc_left, self.out_left)
            eff_r = self._effective_target(tr, enc_right, self.out_right)
            self.out_left = self._ramp_wheel(self.out_left, eff_l, dt)
            self.out_right = self._ramp_wheel(self.out_right, eff_r, dt)
            lim = float(self.cfg.max_wheel_mmps)
            self.out_left = max(-lim, min(lim, self.out_left))
            self.out_right = max(-lim, min(lim, self.out_right))

        # 上报编码器速度（噪声 + 比例误差 + 堵转）
        def report(enc: float, stall: bool) -> int:
            if stall:
                return 0
            v = float(enc)
            if self.cfg.noise_mmps > 0:
                v += self._rng.gauss(0.0, float(self.cfg.noise_mmps))
            return int(round(v * float(self.cfg.odom_scale)))

        sp_l = report(enc_left, self.cfg.stall_left)
        sp_r = report(enc_right, self.cfg.stall_right)

        self._seq = (self._seq + 1) & 0xFFFF
        t_ms = int(round((now - self._t0) * 1000.0)) & 0xFFFFFFFF
        return UpFrame(
            seq=self._seq, t_ms=t_ms, state=self.state, flags=self.flags,
            speed_left=sp_l, speed_right=sp_r,
            yaw=float(yaw_deg), pitch=0.0, roll=0.0,
            # 虚拟固件无真实超声传感器，给固定有效读数使驱动照常发布三路 Range
            us_left=120, us_center=100, us_right=120,
            us_age_10ms=0, gps_fix=0, gps_sat=0,
            longitude=0.0, latitude=0.0, altitude=0.0,
            fault_code=self.fault_code, reset_reason=1,
            imu_age_10ms=0, rx_err_cnt=self._rx_err_cnt, tx_drop_cnt=0,
            batt_mv=int(batt_mv), batt_pct=int(batt_pct),
        )

    def build_up(self, seq: int, up: UpFrame) -> bytes:
        """把 UpFrame 编码为 60 字节上行帧。"""
        return build_up(
            seq=seq, t_ms=up.t_ms, state=up.state, flags=up.flags,
            speed_left=up.speed_left, speed_right=up.speed_right,
            yaw=up.yaw, pitch=up.pitch, roll=up.roll,
            us_left=up.us_left, us_center=up.us_center, us_right=up.us_right,
            us_age_10ms=up.us_age_10ms, gps_fix=up.gps_fix, gps_sat=up.gps_sat,
            longitude=up.longitude, latitude=up.latitude, altitude=up.altitude,
            fault_code=up.fault_code, reset_reason=up.reset_reason,
            imu_age_10ms=up.imu_age_10ms, rx_err_cnt=up.rx_err_cnt,
            tx_drop_cnt=up.tx_drop_cnt, batt_mv=up.batt_mv, batt_pct=up.batt_pct,
        )
