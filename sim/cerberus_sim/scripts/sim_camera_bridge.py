#!/usr/bin/env python3
"""sim_camera_bridge —— 对齐真实相机话题/坐标系，并把 Gazebo 32FC1 深度转 16UC1 毫米。

输入（Gazebo 插件）:
  /camera/rgb/image_raw       rgb8
  /camera/rgb/camera_info
  /sim/camera/depth_raw       32FC1 米
输出（真实节点期望）:
  /camera/color/image_raw    rgb8, frame=camera_optical_frame, best_effort
  /camera/color/camera_info  reliable
  /camera/depth/image_raw    16UC1 毫米, frame=camera_optical_frame, best_effort
静态 TF: camera_link -> camera_optical_frame, rpy=(-pi/2, 0, -pi/2)
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster


def depth_to_mm16(arr):
    """float 米 -> uint16 毫米；非有限/非正写 0，超过 65.535m 饱和到 65535。"""
    a = np.asarray(arr, dtype=np.float32)
    out = np.zeros(a.shape, dtype=np.uint16)
    valid = np.isfinite(a) & (a > 0.0)
    if np.any(valid):
        v = np.clip(np.rint(a[valid] * 1000.0), 0.0, 65535.0).astype(np.uint16)
        out[valid] = v
    return out


def rpy_to_quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


class CameraBridge(Node):
    def __init__(self):
        super().__init__('sim_camera_bridge')
        p = {
            'rgb_topic': '/camera/rgb/image_raw',
            'rgb_info_topic': '/camera/rgb/camera_info',
            'depth_in_topic': '/sim/camera/depth_raw',
            'color_image_topic': '/camera/color/image_raw',
            'color_info_topic': '/camera/color/camera_info',
            'depth_out_topic': '/camera/depth/image_raw',
            'camera_frame': 'camera_link',
            'optical_frame': 'camera_optical_frame',
        }
        for k, v in p.items():
            self.declare_parameter(k, v)
            p[k] = self.get_parameter(k).value

        self.optical = p['optical_frame']
        self.camera_frame = p['camera_frame']

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT)
        info_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE)

        self.pub_color = self.create_publisher(Image, p['color_image_topic'], sensor_qos)
        self.pub_info = self.create_publisher(CameraInfo, p['color_info_topic'], info_qos)
        self.pub_depth = self.create_publisher(Image, p['depth_out_topic'], sensor_qos)

        self.create_subscription(Image, p['rgb_topic'], self.on_rgb, sensor_qos)
        self.create_subscription(CameraInfo, p['rgb_info_topic'], self.on_info, info_qos)
        self.create_subscription(Image, p['depth_in_topic'], self.on_depth_raw, sensor_qos)

        self.tf = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.camera_frame
        t.child_frame_id = self.optical
        q = rpy_to_quat(-math.pi / 2.0, 0.0, -math.pi / 2.0)
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]
        self.tf.sendTransform(t)
        self.get_logger().info(
            f'sim_camera_bridge up: depth {p["depth_in_topic"]} -> {p["depth_out_topic"]} '
            f'(16UC1), frame={self.optical}')

    def on_rgb(self, msg):
        out = Image()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.optical
        out.height = msg.height
        out.width = msg.width
        out.encoding = msg.encoding
        out.is_bigendian = msg.is_bigendian
        out.step = msg.step
        out.data = msg.data
        self.pub_color.publish(out)

    def on_info(self, msg):
        out = CameraInfo()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.optical
        out.height = msg.height
        out.width = msg.width
        out.distortion_model = msg.distortion_model
        out.d = list(msg.d)
        out.k = list(msg.k)
        out.r = list(msg.r)
        out.p = list(msg.p)
        out.binning_x = msg.binning_x
        out.binning_y = msg.binning_y
        out.roi = msg.roi
        self.pub_info.publish(out)

    def on_depth_raw(self, msg):
        if msg.encoding != '32FC1' or msg.height <= 0 or msg.width <= 0:
            self.get_logger().warn(
                f'ignoring depth encoding={msg.encoding} {msg.width}x{msg.height}',
                throttle_duration_sec=5.0)
            return
        h, w = msg.height, msg.width
        arr = np.frombuffer(msg.data, dtype=np.float32).reshape(h, w)
        out_arr = depth_to_mm16(arr)
        out = Image()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.optical
        out.height = h
        out.width = w
        out.encoding = '16UC1'
        out.is_bigendian = 0
        out.step = w * 2
        out.data = out_arr.astype('<u2').tobytes()
        self.pub_depth.publish(out)


def main():
    rclpy.init()
    node = CameraBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
