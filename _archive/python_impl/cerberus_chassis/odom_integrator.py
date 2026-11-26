# 里程计积分
import math
import time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry

from cerberus_chassis.x5_protocol import CHASSIS_MAX_WHEEL_MMPS


class OdomIntegrator:
    """差速里程计：对上行轮速滤波后积分出位姿，并生成 Odometry 与 TF。"""

    DEFAULT_WINDOW = 5   # 中位数滤波窗口长度，100Hz 下约 20~30ms 滞后
    SPIKE_MMPS = 100     # 原始值与中位数相差超过此值(mm/s)即计一次毛刺

    def __init__(self, track_mm: float, window: int = DEFAULT_WINDOW):
        self.track_m = track_mm / 1000.0
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        # 积分步长的计时基准，update() 每帧读写
        self._last_time = time.monotonic()
        # 速度滤波状态
        self.window = max(1, int(window))
        self._buf_l = []          # 左轮速度的中位数窗口
        self._buf_r = []          # 右轮速度的中位数窗口
        self._last_l = 0          # 最近一次通过滤波的左轮速度(mm/s)
        self._last_r = 0
        self.spike_drops = 0      # 被限幅/滤波丢弃的样本数，供上层打日志与诊断

    # 重置位姿与滤波状态
    def reset(self):
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self._last_time = time.monotonic()
        # 滤波窗口一并清空，否则重置后头几帧还在用旧速度
        self._buf_l.clear()
        self._buf_r.clear()
        self._last_l = 0
        self._last_r = 0

    # 更新速度，返回 (v, w)
    def update(self, speed_left_mmps: int, speed_right_mmps: int) -> tuple:
        now = time.monotonic()
        dt = min(now - self._last_time, 0.1)   # 最多 100ms
        self._last_time = now

        # 上行 speed_left/right 存在孤立尖峰，直接积分会把位置顶飞，先过一层滤波
        fl, fr = self._filter(speed_left_mmps, speed_right_mmps)

        vL = fl / 1000.0
        vR = fr / 1000.0
        v = (vL + vR) / 2.0
        w = (vR - vL) / self.track_m

        if abs(w) < 1e-6:
            dx = v * dt * math.cos(self.theta)
            dy = v * dt * math.sin(self.theta)
            dtheta = 0.0
        else:
            R = v / w
            dtheta = w * dt
            dx = R * (math.sin(self.theta + dtheta) - math.sin(self.theta))
            dy = -R * (math.cos(self.theta + dtheta) - math.cos(self.theta))

        self.x += dx
        self.y += dy
        # 必须把这一拍的转角加进去再归一化，否则 yaw 恒为 0（历史 bug：
        # 原地转时里程计认为没转，SLAM 的旋转先验全错，地图无法扩展）
        self.theta = math.atan2(
            math.sin(self.theta + dtheta), math.cos(self.theta + dtheta))

        return v, w          # 返回速度给调用者；位姿已存在 self 里

    # 速度预处理：硬限幅 + 中位数滤波，用于抑制上行帧的尖峰
    def _filter(self, left_mmps: int, right_mmps: int) -> tuple:
        # 速度归零时清窗口：不让旧速度拖后腿，
        # 也避免把下次起步的正常加速误判成毛刺
        if left_mmps == 0 and right_mmps == 0:
            self._buf_l.clear()
            self._buf_r.clear()
            self._last_l = 0
            self._last_r = 0
            return 0, 0

        # 超过底盘物理上限的一定是坏数据，整帧丢弃（左右同源，一个坏则另一个也不可信）
        if abs(left_mmps) > CHASSIS_MAX_WHEEL_MMPS or abs(right_mmps) > CHASSIS_MAX_WHEEL_MMPS:
            self.spike_drops += 1
            return self._last_l, self._last_r   # 保持上一拍的值，单帧仅 10ms，误差可忽略

        self._buf_l.append(left_mmps)
        self._buf_r.append(right_mmps)
        if len(self._buf_l) > self.window:
            self._buf_l.pop(0)
            self._buf_r.pop(0)

        med_l = sorted(self._buf_l)[len(self._buf_l) // 2]
        med_r = sorted(self._buf_r)[len(self._buf_r) // 2]
        # 中位数把这一帧拉回来过也计一次毛刺，否则“未超上限的毛刺”不会被记录
        if abs(left_mmps - med_l) > self.SPIKE_MMPS or abs(right_mmps - med_r) > self.SPIKE_MMPS:
            self.spike_drops += 1

        self._last_l = med_l
        self._last_r = med_r
        return self._last_l, self._last_r

    # 生成 Odometry 消息。底盘帧用 base_footprint：它是车体在地面的投影，
    # 与 URDF 的根 link 一致，否则 TF 会出现两棵互不相连的树
    def to_odom(self, stamp, frame_id='odom', child_frame='base_footprint') -> Odometry:
        odom = Odometry()
        odom.header.frame_id = frame_id
        odom.header.stamp = stamp
        odom.child_frame_id = child_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.theta/2)
        odom.pose.pose.orientation.w = math.cos(self.theta/2)
        # 协方差必须显式给。原来 36 个元素全为 0，robot_localization 会把
        # 「方差 0」当成完美观测，加上固件 yaw 跨 ±180° 回绕，EKF 的
        # /odometry/filtered 协方差会涨到 1e8 量级（实测 3.3e8）——滤波器已经发散
        # 但仍在出数，map->odom 就被这坨错误位姿锁死。
        # 顺序：x y z roll pitch yaw。平面运动，z/rp 给大值表示不可信。
        odom.pose.covariance = [
            0.02, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.02, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 1e3, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 1e3, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 1e3, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.05,
        ]
        # twist 顺序与 pose 相同；EKF 取 vx 与 vyaw。vyaw 方差给 0.15：
        # 平时远大于 IMU 的 0.02 不抢主导，IMU 失效（协方差 -1）时才由它兜底。
        odom.twist.covariance = [
            0.02, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 1e3, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 1e3, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 1e3, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 1e3, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.15,
        ]
        return odom

    # 生成 TF 变换 odom -> base_footprint
    def to_tf(self, stamp, frame_id='odom', child_frame='base_footprint') -> TransformStamped:
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = frame_id
        tf.child_frame_id = child_frame
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        # 平面运动，z 恒为 0
        tf.transform.translation.z = 0.0
        # 绕 z 轴（yaw）的旋转写入 rotation
        tf.transform.rotation.z = math.sin(self.theta/2)
        tf.transform.rotation.w = math.cos(self.theta/2)
        return tf
