#!/usr/bin/env python3
"""sim_target_driver —— 驱动 Gazebo person 模型按 /sim/target_cmd 平滑移动，并发布真值 /sim/person_pose。"""
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from gazebo_msgs.srv import SetEntityState


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class TargetDriver(Node):
    def __init__(self):
        super().__init__('sim_target_driver')
        self.declare_parameter('model_name', 'person_sim')
        self.declare_parameter('speed', 0.2)
        self.declare_parameter('pose_topic', '/sim/person_pose')
        self.declare_parameter('cmd_topic', '/sim/target_cmd')
        self.declare_parameter('initial_x', 1.5)
        self.declare_parameter('initial_y', 0.0)
        self.declare_parameter('z', 0.8)

        self.model = self.get_parameter('model_name').value
        self.speed = float(self.get_parameter('speed').value)
        self.z = float(self.get_parameter('z').value)
        self.x = float(self.get_parameter('initial_x').value)
        self.y = float(self.get_parameter('initial_y').value)
        self.tx, self.ty = self.x, self.y
        self.yaw = 0.0
        self.last_t = time.monotonic()
        self.pending = None

        self.pose_pub = self.create_publisher(PoseStamped, self.get_parameter('pose_topic').value, 10)
        self.create_subscription(PoseStamped, self.get_parameter('cmd_topic').value,
                                 self.on_cmd, 10)
        self.cli = self.create_client(SetEntityState, '/set_entity_state')
        self.timer = self.create_timer(0.05, self.tick)
        self.get_logger().info(
            f'sim_target_driver: model={self.model} start=({self.x:.2f},{self.y:.2f}) '
            f'speed={self.speed}')

    def on_cmd(self, msg):
        self.tx = msg.pose.position.x
        self.ty = msg.pose.position.y

    def tick(self):
        now = time.monotonic()
        dt = max(0.0, min(0.1, now - self.last_t))
        self.last_t = now
        dx, dy = self.tx - self.x, self.ty - self.y
        dist = math.hypot(dx, dy)
        if dist > 1e-4:
            step = min(dist, self.speed * dt)
            self.x += dx / dist * step
            self.y += dy / dist * step
            if step > 1e-6:
                self.yaw = math.atan2(dy, dx)
        self.publish_pose()
        self.send_entity_state()

    def publish_pose(self):
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'odom'
        m.pose.position.x = self.x
        m.pose.position.y = self.y
        m.pose.position.z = 0.0
        q = yaw_to_quat(self.yaw)
        m.pose.orientation.x, m.pose.orientation.y = q[0], q[1]
        m.pose.orientation.z, m.pose.orientation.w = q[2], q[3]
        self.pose_pub.publish(m)

    def send_entity_state(self):
        if not self.cli.service_is_ready():
            return
        if self.pending is not None and not self.pending.done():
            return
        req = SetEntityState.Request()
        req.state.name = self.model
        req.state.reference_frame = 'world'
        req.state.pose.position.x = self.x
        req.state.pose.position.y = self.y
        req.state.pose.position.z = self.z
        q = yaw_to_quat(self.yaw)
        req.state.pose.orientation.x, req.state.pose.orientation.y = q[0], q[1]
        req.state.pose.orientation.z, req.state.pose.orientation.w = q[2], q[3]
        self.pending = self.cli.call_async(req)


def main():
    rclpy.init()
    node = TargetDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
