#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""假底盘节点：没有 STM32 底盘时，把「底盘侧」的 ROS 接口补齐。

它扮演 cerberus_chassis 的对外契约，供 remote_bridge / 网页使用：
  发布  /odom                  nav_msgs/Odometry      20Hz（由 /cmd_vel 积分）
  发布  /diagnostics           DiagnosticArray        1Hz（batt_v/state/... 同真实驱动）
  发布  /cerberus/mode/state   String                 1Hz
  服务  /chassis/estop         SetBool                true=锁存急停
  服务  /chassis/clear_fault   Trigger
  服务  /cerberus/mode/set_mode SetMode
  服务  /cerberus/mode/get_mode Trigger
  订阅  /cmd_vel               Twist

本节点只出 ROS 数据（/odom /diagnostics /mode/state + 急停等 service），
MQTT 上行/下行全由 remote_bridge 真实链路完成，不经任何模拟设备。

用法：
    python3 TOOLS/web/fake_chassis.py
    python3 TOOLS/web/fake_chassis.py --cmd-vel-topic cmd_vel_teleop
"""

import argparse
import math

import rclpy
from cerberus_msgs.srv import SetMode
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

TRACK_MM = 211          # 与 params.yaml 一致
MAX_WHEEL_MMPS = 300    # 固件单轮限幅


class FakeChassis(Node):
    def __init__(self, cmd_vel_topic):
        super().__init__('fake_chassis')
        self.estop = False
        self.mode = 'idle'
        self.vx = 0.0
        self.wz = 0.0
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.batt_v = 12.2
        self.last_cmd = 0.0
        self.cmd_timeout = 0.5

        self.pub_odom = self.create_publisher(Odometry, 'odom', 10)
        self.pub_diag = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.pub_mode = self.create_publisher(String, '/cerberus/mode/state', 10)

        self.create_subscription(Twist, cmd_vel_topic, self.on_cmd, 10)

        self.create_service(SetBool, 'chassis/estop', self.on_estop)
        self.create_service(Trigger, 'chassis/clear_fault', self.on_clear_fault)
        self.create_service(SetMode, 'cerberus/mode/set_mode', self.on_set_mode)
        self.create_service(Trigger, 'cerberus/mode/get_mode', self.on_get_mode)

        self.create_timer(0.05, self.tick)      # 20Hz 里程计
        self.create_timer(1.0, self.tick_diag)  # 1Hz 诊断 + 模式
        self.get_logger().info(f'fake_chassis started, cmd_vel={cmd_vel_topic}')

    # ---- 订阅 ----
    def on_cmd(self, msg):
        if self.estop:
            self.vx = self.wz = 0.0
            return
        self.vx = msg.linear.x
        self.wz = msg.angular.z
        self.last_cmd = self.get_clock().now().nanoseconds / 1e9
        if self.mode == 'idle' and (self.vx or self.wz):
            self.mode = 'teleop'

    # ---- 服务 ----
    def on_estop(self, req, resp):
        self.estop = bool(req.data)
        if self.estop:
            self.vx = self.wz = 0.0
            self.mode = 'estop'
        elif self.mode == 'estop':
            self.mode = 'idle'
        resp.success = True
        resp.message = f'estop={self.estop}'
        self.get_logger().warn(f'estop -> {self.estop}')
        return resp

    def on_clear_fault(self, req, resp):
        resp.success = True
        resp.message = 'no fault (fake chassis)'
        return resp

    def on_set_mode(self, req, resp):
        self.mode = req.mode or 'idle'
        resp.success = True
        resp.message = f'mode={self.mode}'
        self.get_logger().info(f'mode -> {self.mode}')
        return resp

    def on_get_mode(self, req, resp):
        resp.success = True
        resp.message = self.mode
        return resp

    # ---- 周期 ----
    def tick(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if self.last_cmd and now - self.last_cmd > self.cmd_timeout:
            self.vx = self.wz = 0.0        # 看门狗：断流即停
        dt = 0.05
        self.yaw += self.wz * dt
        self.x += self.vx * math.cos(self.yaw) * dt
        self.y += self.vx * math.sin(self.yaw) * dt
        self.batt_v = max(10.5, self.batt_v - 0.00002)

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_footprint'
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        msg.twist.twist.linear.x = self.vx
        msg.twist.twist.angular.z = self.wz
        self.pub_odom.publish(msg)

    def tick_diag(self):
        half = TRACK_MM / 2.0 / 1000.0
        left = (self.vx - self.wz * half) * 1000.0
        right = (self.vx + self.wz * half) * 1000.0
        clamp = lambda v: max(-MAX_WHEEL_MMPS, min(MAX_WHEEL_MMPS, v))  # noqa: E731

        status = DiagnosticStatus()
        status.name = 'fake_chassis'
        status.hardware_id = 'sim'
        status.level = DiagnosticStatus.OK if not self.estop else DiagnosticStatus.WARN
        status.message = 'estop latched (sim)' if self.estop else 'sim running'
        kv = {
            'state': 'ESTOP' if self.estop else 'RUN',
            'flags': '0',
            'fault_code': '0',
            'reset_reason': 'POR',
            'link_alive': 'False',
            'batt_mv': str(int(self.batt_v * 1000)),
            'batt_v': f'{self.batt_v:.2f}',
            'batt_pct': str(max(0, min(100, int((self.batt_v - 10.5) / 2.1 * 100)))),
            'gps_fix': '0',
            'gps_sat': '0',
            'us_age_ms': '20',
            'imu_age_ms': '20',
            'speed_left_mmps': str(int(clamp(left))),
            'speed_right_mmps': str(int(clamp(right))),
        }
        status.values = [KeyValue(key=k, value=v) for k, v in kv.items()]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [status]
        self.pub_diag.publish(arr)

        m = String()
        m.data = self.mode
        self.pub_mode.publish(m)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--cmd-vel-topic', default='cmd_vel',
                   help='remote_bridge 的 teleop_topic；启用了任务层时是 cmd_vel_mux')
    args, _ = p.parse_known_args()
    rclpy.init()
    node = FakeChassis(args.cmd_vel_topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
