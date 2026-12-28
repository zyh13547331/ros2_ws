#!/usr/bin/env python3
"""sim_detector —— 用动态目标真值把 person 圆柱投影成检测框，模拟 vision_node 输出。

订阅 /sim/person_pose、机器人真值里程计、/camera/color/camera_info、/camera/color/image_raw，
在每帧图像上发布 /cerberus/detections (DetectionArray, frame=camera_optical_frame)。
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image
from cerberus_msgs.msg import Detection, DetectionArray


def R_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SimDetector(Node):
    def __init__(self):
        super().__init__('sim_detector')
        self.declare_parameter('person_pose_topic', '/sim/person_pose')
        self.declare_parameter('ground_truth_odom_topic', '/ground_truth/odom')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('color_image_topic', '/camera/color/image_raw')
        self.declare_parameter('detections_topic', '/cerberus/detections')
        self.declare_parameter('confidence', 0.9)
        self.declare_parameter('noise_bbox_px', 0.0)
        self.declare_parameter('noise_conf', 0.0)
        self.declare_parameter('camera_x', 0.176)
        self.declare_parameter('camera_y', 0.0)
        self.declare_parameter('camera_z', 0.140)
        self.declare_parameter('person_radius', 0.18)
        self.declare_parameter('optical_frame', 'camera_optical_frame')

        self.confidence = float(self.get_parameter('confidence').value)
        self.noise_bbox = float(self.get_parameter('noise_bbox_px').value)
        self.noise_conf = float(self.get_parameter('noise_conf').value)
        self.optical = self.get_parameter('optical_frame').value
        self.person = None
        self.odom = None
        self.K = None

        self.cam_t = np.array([
            float(self.get_parameter('camera_x').value),
            float(self.get_parameter('camera_y').value),
            float(self.get_parameter('camera_z').value)])
        # camera_link -> camera_optical_frame: rpy=(-pi/2, 0, -pi/2)
        self.R_base_opt = R_from_rpy(-math.pi / 2.0, 0.0, -math.pi / 2.0)
        r = float(self.get_parameter('person_radius').value)
        az = np.linspace(0.0, 2.0 * math.pi, 16, endpoint=False)
        zs = np.linspace(0.05, 1.55, 4)
        self.samples = np.array(
            [[r * math.cos(a), r * math.sin(a), z] for a in az for z in zs], dtype=np.float64)
        self.rng = np.random.default_rng(12345)

        self.create_subscription(PoseStamped, self.get_parameter('person_pose_topic').value,
                                 self.on_person, 10)
        self.create_subscription(Odometry, self.get_parameter('ground_truth_odom_topic').value,
                                 self.on_odom, 20)
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self.on_info, 10)
        self.create_subscription(Image, self.get_parameter('color_image_topic').value,
                                 self.on_image, qos_profile_sensor_data)
        self.pub = self.create_publisher(DetectionArray, self.get_parameter('detections_topic').value, 10)
        self.get_logger().info('sim_detector ready')

    def on_person(self, msg):
        self.person = msg

    def on_odom(self, msg):
        self.odom = msg

    def on_info(self, msg):
        self.K = list(msg.k)

    def on_image(self, img):
        out = DetectionArray()
        out.header.stamp = img.header.stamp
        out.header.frame_id = self.optical
        if self.person is not None and self.odom is not None and self.K is not None:
            det = self.project(img, self.person, self.odom)
            if det is not None:
                out.detections.append(det)
        self.pub.publish(out)

    def project(self, img, person, odom):
        fx, fy, cx, cy = self.K[0], self.K[4], self.K[2], self.K[5]
        if fx <= 0 or fy <= 0:
            return None
        p = odom.pose.pose.position
        yaw = yaw_from_quat(odom.pose.pose.orientation)
        px, py = person.pose.position.x, person.pose.position.y

        pts_odom = np.empty((self.samples.shape[0], 3), dtype=np.float64)
        pts_odom[:, 0] = px + self.samples[:, 0]
        pts_odom[:, 1] = py + self.samples[:, 1]
        pts_odom[:, 2] = self.samples[:, 2]

        # odom -> base_footprint
        c, s = math.cos(yaw), math.sin(yaw)
        d = pts_odom - np.array([p.x, p.y, p.z])
        base = np.empty_like(d)
        base[:, 0] = c * d[:, 0] + s * d[:, 1]
        base[:, 1] = -s * d[:, 0] + c * d[:, 1]
        base[:, 2] = d[:, 2]
        # base_footprint -> optical
        rel = base - self.cam_t
        opt = (self.R_base_opt.T @ rel.T).T
        z = opt[:, 2]
        valid = z > 0.05
        if not np.any(valid):
            return None
        opt = opt[valid]
        u = fx * opt[:, 0] / opt[:, 2] + cx
        v = fy * opt[:, 1] / opt[:, 2] + cy
        w, h = int(img.width), int(img.height)
        inside = (u >= 0.0) & (u < w) & (v >= 0.0) & (v < h)
        if not np.any(inside):
            return None
        x0, x1 = float(u[inside].min()), float(u[inside].max())
        y0, y1 = float(v[inside].min()), float(v[inside].max())
        if self.noise_bbox > 0:
            x0 += float(self.rng.normal(0, self.noise_bbox))
            x1 += float(self.rng.normal(0, self.noise_bbox))
            y0 += float(self.rng.normal(0, self.noise_bbox))
            y1 += float(self.rng.normal(0, self.noise_bbox))
        x0 = max(0.0, min(w - 1.0, x0))
        x1 = max(0.0, min(float(w), x1))
        y0 = max(0.0, min(h - 1.0, y0))
        y1 = max(0.0, min(float(h), y1))
        if (x1 - x0) < 4.0 or (y1 - y0) < 4.0:
            return None
        conf = self.confidence
        if self.noise_conf > 0:
            conf += float(self.rng.normal(0, self.noise_conf))
        conf = max(0.0, min(1.0, conf))
        det = Detection()
        det.class_id = 0
        det.class_name = 'person'
        det.confidence = conf
        det.x_min = x0
        det.y_min = y0
        det.x_max = x1
        det.y_max = y1
        det.track_id = 0
        return det


def main():
    rclpy.init()
    node = SimDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
