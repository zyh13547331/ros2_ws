#!/usr/bin/env python3
"""给 amcl 发布一次初始位姿，等价于 RViz 里点 "2D Pose Estimate"。

为什么需要它：nav2_params.yaml 里 amcl 的 set_initial_pose 是 false，
不发初始位姿 amcl 就不会发布 map->odom，整个 map 坐标系都不存在。
之所以不敢默认给 (0,0,0)：EKF 的 odom yaw 来自 IMU 绝对航向，每次上电
朝向都不一样，默认值很容易是错的，而且错了不会报错——比不定位更危险。
所以让调用方显式给值。

单独运行：
  ros2 run cerberus_bringup set_initial_pose.py --ros-args -p pose:="1.20,-0.50,90"
  # x=1.20m, y=-0.50m, yaw=90°（逆时针为正）

由 bringup.launch.py 通过 initial_pose:="x,y,yaw" 调用。
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from geometry_msgs.msg import PoseWithCovarianceStamped

# 发的次数：amcl 可能还在初始化，只发一次容易丢
PUBLISH_TIMES = 6          # 发几次
PUBLISH_PERIOD = 0.5
MATCH_TIMEOUT = 8.0        # 最多等多久让 DDS 发现完成


class InitialPosePublisher(Node):

    def __init__(self):
        super().__init__('set_initial_pose')
        self.valid = False
        self.left = 0

        self.declare_parameter('pose', '')
        raw = str(self.get_parameter('pose').value).strip()
        if not raw:
            self.get_logger().error(
                '参数 pose 为空；用法: -p pose:="x,y,yaw度"，例如 "0,0,90"')
            return

        try:
            parts = [float(v) for v in raw.replace(' ', '').split(',')]
            if len(parts) != 3:
                raise ValueError
            x, y, yaw_deg = parts
        except ValueError:
            self.get_logger().error(
                '参数 pose 格式不对: "%s"；应为 "x,y,yaw度"，例如 "0,0,90"' % raw)
            return

        yaw = math.radians(yaw_deg)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        # 只给 x/y/yaw 三个方向方差，其余保持 0（表示"未知但不确定度不参与"）。
        # 0.25 -> 标准差 0.5m；0.0687 -> 标准差约 15°
        cov = [0.0] * 36
        cov[0] = 0.25
        cov[7] = 0.25
        cov[35] = 0.0687
        msg.pose.covariance = cov

        self._msg = msg
        self._x, self._y, self._yaw_deg = x, y, yaw_deg
        self.left = PUBLISH_TIMES
        self._t0 = time.monotonic()
        self._started = False
        self.valid = True

        self.pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose',
            # durability 必须是 TRANSIENT_LOCAL。amcl 侧订阅要求 TRANSIENT_LOCAL，
            # 而 VOLATILE 发布端 < TRANSIENT_LOCAL 订阅端是不兼容的：
            #   实测启动时刷 "New subscription discovered on '/initialpose',
            #   requesting incompatible QoS ... Last incompatible policy: DURABILITY"，
            #   初始位姿根本没送达，amcl 一直在报 "Please set the initial pose"。
            # 反过来 TRANSIENT_LOCAL 发布端既能匹配 VOLATILE 也能匹配 TRANSIENT_LOCAL 订阅端。
            QoSProfile(depth=1,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(PUBLISH_PERIOD, self._tick)

    def _tick(self):
        # 关键：必须等 DDS 发现完成、确认 amcl 的订阅真的连上了再发。
        # 实测教训：在节点创建后直接连发 4 条（1.2s 内）会**全部丢失** ——
        # amcl 日志里根本没有 "initialPoseReceived"，位姿完全没生效；
        # 而事后手动 `ros2 topic pub` 一次就立刻生效。区别只在发现是否已完成。
        if not self._started:
            matched = self.pub.get_subscription_count()
            if matched == 0:
                if time.monotonic() - self._t0 < MATCH_TIMEOUT:
                    return
                self.get_logger().warn(
                    '等待 %.0f s 仍没发现 /initialpose 订阅者，仍然尝试发送'
                    % MATCH_TIMEOUT)
            else:
                self.get_logger().info(
                    '已连上 %d 个 /initialpose 订阅者，开始发送' % matched)
            self._started = True

        self._msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self._msg)
        self.left -= 1
        if self.left <= 0:
            self.get_logger().info(
                '已发布初始位姿: x=%.3f m, y=%.3f m, yaw=%.1f°'
                % (self._x, self._y, self._yaw_deg))


def main():
    rclpy.init()
    node = InitialPosePublisher()
    try:
        if node.valid:
            # 用 spin_once 循环而不是 spin，发完就能干净退出。
            # 硬超时 = 等发现 + 发布窗口 + 余量，无论如何都要退出，不能卡住宿主。
            deadline = time.monotonic() + MATCH_TIMEOUT + 8.0
            while rclpy.ok() and node.left > 0 and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            if node.left > 0 and rclpy.ok():
                node.get_logger().warn(
                    '超时仍未发完（剩 %d 次），强制退出以免拖住 launch' % node.left)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
