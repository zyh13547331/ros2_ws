# 速度意图 + cmd_vel 看门狗
import threading
import time
from typing import Optional


class VelocityIntent:
    """左右轮目标轮速 + 指令看门狗 + 「底盘不受控」的延时撤销。

    看门狗用于覆盖 STM32 那 500ms 链路超时管不到的情况：
    链路正常、但上位机（导航栈/遥控）已崩或卡死，下行仍在周期重发旧指令。

    线程安全：update_from_twist()/check_timeout() 跑在 rclpy 执行器线程，
    observe_motion_allowed() 跑在串口接收线程（上行 100Hz）。两边会同时读写
    左右目标，必须加锁 —— 否则会出现「刚下发的目标被另一线程擦掉」的竞态：
    上行 100Hz、下行只有 50Hz，一个目标存活期内会到 2 帧上行，被擦掉的概率很高。

    本类只管速度与计时，不碰安全位（CMD_ENABLE 等），也不碰串口。
    """

    def __init__(self, track_mm: float, max_mmps: int, timeout_s: float,
                 stall_grace_s: float = 0.3, deadband_mmps: float = 0.0,
                 deadband_floor_mmps: float = 0.0, logger=None):
        self.track_mm = track_mm     # 轮距 mm，用于差速解算
        self.max_mmps = max_mmps     # 单轮速度上限 mm/s
        self.timeout_s = timeout_s   # 指令有效期 s，<=0 表示关闭看门狗
        # 底盘轮速死区（mm/s）：|目标| 落在 (floor, deadband) 之间时抬到 deadband。
        # 实测这台的电机在 90mm/s 空载下仍不转、100mm/s 才起转（固件 PWM 死区 +
        # 履带静摩擦），不补偿的话 Nav2 收尾/低速转向会“只发指令不走”。0 = 关闭。
        self.deadband_mmps = abs(deadband_mmps)
        self.deadband_floor_mmps = abs(deadband_floor_mmps)
        self.logger = logger
        # 底盘上报“不受控”后，要持续这么久才真的撤销速度意图，见 observe_motion_allowed()
        self.stall_grace_s = stall_grace_s
        self._lock = threading.Lock()
        self._left = 0               # 左轮目标轮速 mm/s
        self._right = 0              # 右轮目标轮速 mm/s
        self._last_cmd_time: Optional[float] = None  # 最后一次收到 cmd_vel 的单调时刻
        self._expired = False        # 当前是否已判定指令超时
        self._not_allowed_since: Optional[float] = None  # 底盘开始“不受控”的时刻

    # ---- 只读访问 ----
    @property
    def left(self) -> int:
        with self._lock:
            return self._left

    @property
    def right(self) -> int:
        with self._lock:
            return self._right

    @property
    def expired(self) -> bool:
        with self._lock:
            return self._expired

    def targets(self) -> tuple:
        """一次性取回左右目标。左右分两次读会被接收线程插进来改掉。"""
        with self._lock:
            return self._left, self._right

    # 距上次收到 cmd_vel 的秒数；None 表示上电后还没收到过
    @property
    def age(self) -> Optional[float]:
        with self._lock:
            if self._last_cmd_time is None:
                return None
            return time.monotonic() - self._last_cmd_time

    # ---- 写入 ----
    # Twist(m/s, rad/s) -> 左右轮目标轮速(mm/s)：差速解算 + 限幅，并喂狗
    def update_from_twist(self, msg):
        v = msg.linear.x * 1000.0
        w = msg.angular.z
        vl = int(v - w * self.track_mm / 2)
        vr = int(v + w * self.track_mm / 2)
        c = self.max_mmps
        vl = self._deadband(max(-c, min(c, vl)))
        vr = self._deadband(max(-c, min(c, vr)))
        with self._lock:
            self._left = vl
            self._right = vr
            self._last_cmd_time = time.monotonic()
            self._expired = False
            self._not_allowed_since = None

    def _deadband(self, value: int) -> int:
        """轮速死区补偿：0 保持 0；(floor, deadband) 抬到 deadband，符号不变。

        floor 以下视为噪声直接归零，否则导航控制器在终点附近发出的 1~5mm/s
        抖动会把原地停车变成“一直以 90mm/s 咕涌”。
        """
        if self.deadband_mmps <= 0.0 or value == 0:
            return value
        mag = abs(value)
        if mag < self.deadband_floor_mmps:
            return 0
        if mag < self.deadband_mmps:
            if self.logger is not None:
                self.logger.warn(
                    f'轮速 {value}mm/s 落在死区，已抬到 ±{self.deadband_mmps:.0f}'
                    f'（死区补偿）', throttle_duration_sec=5.0)
            return int(self.deadband_mmps) if value > 0 else -int(
                self.deadband_mmps)
        return value

    # 喂狗：记录时刻并清除超时状态
    def feed(self):
        with self._lock:
            self._last_cmd_time = time.monotonic()
            self._expired = False
            self._not_allowed_since = None

    # 撤销速度意图（急停、链路失联、底盘确实不受控时调用）
    def clear(self):
        with self._lock:
            self._left = 0
            self._right = 0

    def observe_motion_allowed(self, allowed: bool) -> bool:
        """底盘上报「不在受控运行」时，由本方法延时撤销速度意图。

        为什么必须延时（原来是无条件立刻 clear()，这是个真 bug）：
        上行 100Hz / 下行 50Hz。底盘在被固件反向保护拒绝、刚使能还没进 RUN、
        正在按斜坡降速的瞬间，都可能有一两帧不带 FLAG_MOTION_EN。此时若立刻
        clear()，会把刚下发的目标擦成 0，20ms 后的下行就发 0 —— 命令被吃掉，
        现象是「起步迟钝、偶发不动、倒退怎么按都不走」。
        持续 stall_grace_s 都不受控，才认为是真的不受控。

        返回 True 表示本次调用刚刚撤销了速度意图（调用方可打一条日志）。
        """
        now = time.monotonic()
        with self._lock:
            if allowed:
                self._not_allowed_since = None
                return False
            if self._not_allowed_since is None:
                self._not_allowed_since = now
                return False
            if now - self._not_allowed_since < self.stall_grace_s:
                return False
            # 已经连续不受控超过宽限期：撤销，并且只在有目标可撤时报一次
            if self._left == 0 and self._right == 0:
                return False
            self._left = 0
            self._right = 0
            return True

    def check_timeout(self) -> bool:
        """在下行定时器里周期调用，判定超时后顺手撤销速度意图。

        只在“刚判定超时”那一拍返回 True，调用方打一条日志即可，不必自己记状态。
        """
        if self.timeout_s <= 0.0:
            return False  # 参数为 0 表示主动关闭看门狗
        with self._lock:
            if self._last_cmd_time is None:
                return False  # 还没收到过指令，本来就不动，不必报警
            if time.monotonic() - self._last_cmd_time <= self.timeout_s:
                self._expired = False
                return False
            if self._expired:
                return False  # 已在超时状态，不重复报
            self._expired = True
            self._left = 0
            self._right = 0
            return True
