#!/usr/bin/env python3
"""sim/scripts/odom_tf.py —— 订阅 /odom（p3d 发的 Gazebo 真实位姿），补发 odom→base_footprint TF

为什么需要它：
  本机 gazebo_ros_diff_drive 的 odom 不可信（不管 odometry_source 写 0/1，都按
  cmd_vel 硬积分：车体不动 /odom 也照涨）。改为：
    - diff_drive 插件只做 /cmd_vel → 两轮关节（publish_odom / publish_odom_tf 关）；
    - gazebo_ros_p3d 插件读 Gazebo 真实位姿，直接发 /odom（frame: odom,
      child: base_footprint）；
    - p3d 不发 TF，本节点订阅 /odom 并把它的位姿转成 odom→base_footprint TF。

用法：由 robot.launch.py 自动拉起。
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomTf(Node):
    def __init__(self):
        super().__init__('odom_tf')
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, 'odom', self.on_odom, 50)

    def on_odom(self, msg):
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = msg.header.frame_id or 'odom'
        t.child_frame_id = msg.child_frame_id or 'base_footprint'
        p = msg.pose.pose
        t.transform.translation.x = p.position.x
        t.transform.translation.y = p.position.y
        t.transform.translation.z = p.position.z
        t.transform.rotation.x = p.orientation.x
        t.transform.rotation.y = p.orientation.y
        t.transform.rotation.z = p.orientation.z
        t.transform.rotation.w = p.orientation.w
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    node = OdomTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
