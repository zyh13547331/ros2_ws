#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sim_chassis_firmware —— pty 虚拟底盘固件进程（仅仿真）。

在 pty 主端按 x5_protocol 收发：读下行命令帧喂 FirmwareModel，100Hz 写上行
遥测帧；同时 50Hz 把模型输出轮速换算为 /cmd_vel_sim（Twist），并订阅
/ground_truth/odom 得到编码器轮速与 yaw。
"""
import math
import os
import pty
import select
import sys
import time
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

# 车体(base_footprint)坐标系下的三个超声波探头：x, y, 朝向 yaw(rad)
# 与 car_v3 URDF 的 ultrasonic_{center,left,right}_link 一致。
_US_PROBES = (
    ('center', 0.186, 0.0, 0.0),
    ('left', 0.123, 0.109, math.pi / 2.0),
    ('right', 0.123, -0.109, -math.pi / 2.0),
)
_US_INVALID = 0xFFFF
_US_MAX_RANGE = 4.0
_US_HALF_FOV = 0.26 / 2.0   # 与 chassis_driver 发布的 Range.field_of_view 对齐

from cerberus_sim.firmware_model import (
    FirmwareModel, load_firmware_config, FrameStreamParser, parse_down,
    STATE_DISABLED,
)

DEFAULT_CONFIG_REL = os.path.join('config', 'firmware.yaml')


class SimChassisFirmware(Node):
    def __init__(self):
        super().__init__('sim_chassis_firmware')
        self.declare_parameter('pty_link', '/tmp/cerberus_chassis_pty')
        self.declare_parameter('firmware_model', 'ideal')
        self.declare_parameter('config_file', '')
        self.declare_parameter('ground_truth_odom_topic', '/ground_truth/odom')
        self.declare_parameter('sim_cmd_topic', '/cmd_vel_sim')
        self.declare_parameter('track_mm', 324.0)
        self.declare_parameter('stall_left', False)
        self.declare_parameter('stall_right', False)
        # 超声波近似：用 2D 雷达 /scan 在三个探头 FOV 内的最近点换算距离。
        # 真车由底盘 MCU 的超声波测距上报；仿真里没有超声传感器插件，
        # 不对 /scan 取样就只能给固定假读数（会在车前 1m 凭空造障碍）。
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('laser_x', 0.050)
        self.declare_parameter('laser_y', 0.0)
        self._laser_xy = (
            float(self.get_parameter('laser_x').value),
            float(self.get_parameter('laser_y').value),
        )
        self._us_cm = (_US_INVALID, _US_INVALID, _US_INVALID)

        self.pty_link = str(self.get_parameter('pty_link').value)
        self.profile = str(self.get_parameter('firmware_model').value or 'ideal')
        config_file = str(self.get_parameter('config_file').value or '')
        if not config_file:
            config_file = self._default_config_file()
        cfg = load_firmware_config(config_file, self.profile)
        cfg.stall_left = bool(self.get_parameter('stall_left').value) or cfg.stall_left
        cfg.stall_right = bool(self.get_parameter('stall_right').value) or cfg.stall_right
        self.model = FirmwareModel(cfg)
        self.track_mm = float(self.get_parameter('track_mm').value)

        self.master_fd = -1
        self.parser = FrameStreamParser(expect='down')
        self._last_write_ok = 0.0
        self._rx_err_seen = 0
        self._enc_left = 0.0
        self._enc_right = 0.0
        self._yaw_deg = 0.0
        self._last_step_t = None
        self._rebuild_reason = ''

        self._create_pty()

        odom_topic = str(self.get_parameter('ground_truth_odom_topic').value)
        cmd_topic = str(self.get_parameter('sim_cmd_topic').value)
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.create_subscription(Odometry, odom_topic, self._on_odom, 50)
        self.create_subscription(
            LaserScan, str(self.get_parameter('scan_topic').value),
            self._on_scan, 10)

        self.io_timer = self.create_timer(0.01, self._io_tick)      # 100Hz
        self.cmd_timer = self.create_timer(0.02, self._publish_cmd)  # 50Hz
        self.get_logger().info(
            f'sim_chassis_firmware ready: profile={self.profile} pty={self.pty_link} '
            f'config={config_file}')

    def _default_config_file(self):
        try:
            from ament_index_python.packages import get_package_share_directory
            p = os.path.join(get_package_share_directory('cerberus_sim'),
                             'config', 'firmware.yaml')
            if os.path.isfile(p):
                return p
        except Exception:
            pass
        here = os.path.dirname(os.path.abspath(__file__))
        for cand in (
            os.path.join(here, '..', 'config', 'firmware.yaml'),
            os.path.join(here, '..', '..', 'config', 'firmware.yaml'),
        ):
            if os.path.isfile(cand):
                return os.path.abspath(cand)
        return ''

    # ------------------------------------------------------------------ pty
    def _create_pty(self):
        master, slave = pty.openpty()
        try:
            tty.setraw(slave)
        except Exception:
            pass
        slave_name = os.ttyname(slave)
        try:
            if os.path.islink(self.pty_link) or os.path.exists(self.pty_link):
                os.unlink(self.pty_link)
            os.symlink(slave_name, self.pty_link)
        except Exception as exc:
            self.get_logger().warn(f'建立 pty symlink 失败：{exc}')
        os.close(slave)
        os.set_blocking(master, False)
        if self.master_fd >= 0:
            try:
                os.close(self.master_fd)
            except Exception:
                pass
        self.master_fd = master
        self.parser = FrameStreamParser(expect='down')
        self.get_logger().info(f'虚拟固件 pty 已创建：{self.pty_link} -> {slave_name}')

    def _rebuild_pty(self, reason: str):
        now = time.monotonic()
        # 没有从端打开时写主端会持续 EIO；不要每拍重建，限频 2s 一次
        if now - self._last_write_ok < 2.0:
            return
        if self._rebuild_reason == reason and now - getattr(self, '_last_rebuild', 0.0) < 2.0:
            return
        self._last_rebuild = now
        self._rebuild_reason = reason
        self.get_logger().warn(f'重建虚拟固件 pty（{reason}）')
        try:
            self._create_pty()
        except Exception as exc:
            self.get_logger().error(f'重建 pty 失败：{exc}')
            self.master_fd = -1

    # ------------------------------------------------------------------ 回调
    def _on_scan(self, msg: LaserScan):
        lx, ly = self._laser_xy
        amin = float(msg.angle_min)
        ainc = float(msg.angle_increment)
        rmin = float(msg.range_min)
        rmax = float(msg.range_max)
        best = [float('inf')] * 3
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < rmin or r >= rmax:
                continue
            th = amin + i * ainc
            xb = lx + r * math.cos(th)
            yb = ly + r * math.sin(th)
            for k, (_nm, px, py, yaw) in enumerate(_US_PROBES):
                dx = xb - px
                dy = yb - py
                d = math.hypot(dx, dy)
                if d < 0.02 or d > _US_MAX_RANGE or d >= best[k]:
                    continue
                bearing = math.atan2(dy, dx) - yaw
                while bearing > math.pi:
                    bearing -= 2.0 * math.pi
                while bearing < -math.pi:
                    bearing += 2.0 * math.pi
                if abs(bearing) <= _US_HALF_FOV:
                    best[k] = d
        cm = []
        for d in best:
            if math.isinf(d):
                cm.append(_US_INVALID)
            else:
                cm.append(max(2, min(400, int(round(d * 100.0)))))
        self._us_cm = (cm[0], cm[1], cm[2])

    def _on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        # gazebo_ros_p3d 的 twist 是世界坐标系速度：转成车体前向速度，
        # 否则车头不朝 +x 时编码器轮速会算错，真实 odom 在转弯时漂移。
        vx_w = float(msg.twist.twist.linear.x)
        vy_w = float(msg.twist.twist.linear.y)
        v = vx_w * math.cos(yaw) + vy_w * math.sin(yaw)
        w = float(msg.twist.twist.angular.z)
        half = (self.track_mm / 1000.0) * 0.5
        self._enc_left = (v - w * half) * 1000.0
        self._enc_right = (v + w * half) * 1000.0
        self._yaw_deg = math.degrees(yaw)

    def _io_tick(self):
        now = time.monotonic()
        if self.master_fd < 0:
            if now - self._last_write_ok >= 2.0:
                self._last_rebuild = 0.0
                self._rebuild_pty('master-invalid')
            return

        # 读下行指令
        try:
            r, _, _ = select.select([self.master_fd], [], [], 0.0)
        except Exception:
            r = []
        if r:
            try:
                data = os.read(self.master_fd, 4096)
            except OSError:
                data = b''
            for byte in data:
                frame = self.parser.push(byte)
                if frame is None:
                    continue
                cmd = parse_down(frame)
                if cmd is not None:
                    self.model.on_command(cmd, now)

        # 步进模型
        dt = 0.01 if self._last_step_t is None else max(0.0, min(0.1, now - self._last_step_t))
        self._last_step_t = now
        up = self.model.step(dt, now, self._enc_left, self._enc_right,
                             yaw_deg=self._yaw_deg,
                             batt_mv=11800, batt_pct=85)
        # 用 /scan 换算出的真实障碍距离覆盖模型里的固定超声占位值
        up.us_center, up.us_left, up.us_right = self._us_cm
        frame = self.model.build_up(up.seq, up)

        # 写上行遥测
        try:
            n = os.write(self.master_fd, frame)
            if n == len(frame):
                self._last_write_ok = now
        except OSError as exc:
            if getattr(exc, 'errno', None) == 9:      # EBADF：fd 失效，立即重建
                self._last_write_ok = 0.0
                self._last_rebuild = 0.0
                self._rebuild_pty('EBADF')
            else:
                # EIO：从端未打开；保留当前 master，等待从端重连或超时后重建
                self._rebuild_pty(f'write:{exc.errno}')

    def _publish_cmd(self):
        out_l = float(self.model.out_left)
        out_r = float(self.model.out_right)
        tw = Twist()
        tw.linear.x = (out_l + out_r) / 2000.0
        tw.angular.z = (out_r - out_l) / self.track_mm if self.track_mm > 0 else 0.0
        self.cmd_pub.publish(tw)


def main(argv=None):
    rclpy.init(args=argv)
    node = SimChassisFirmware()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if node.master_fd >= 0:
                os.close(node.master_fd)
        except Exception:
            pass
        try:
            if os.path.islink(node.pty_link):
                os.unlink(node.pty_link)
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
