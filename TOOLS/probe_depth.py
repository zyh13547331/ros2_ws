#!/usr/bin/env python3
"""一次性诊断：某检测框内的深度到底有多少有效点、中位距离多少。

用来判断「语义点云是 0」到底是
  a) 深度回波本来就稀疏（太远/深色/网面）
  b) 还是代码/阈值问题
"""
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

from cerberus_msgs.msg import DetectionArray


class Probe(Node):
    def __init__(self):
        super().__init__('depth_probe')
        self.depth = None
        self.dets = None
        self.done = False
        self.create_subscription(
            Image, '/camera/depth/image_raw', self.on_depth,
            rclpy.qos.qos_profile_sensor_data)
        self.create_subscription(
            DetectionArray, '/cerberus/tracks', self.on_det, 10)
        self.create_timer(0.5, self.report)

    def on_depth(self, message):
        raw = np.frombuffer(message.data, dtype=np.uint16)
        stride = message.step // 2
        self.depth = raw.reshape(message.height, stride)[:, :message.width]

    def on_det(self, message):
        self.dets = message

    def report(self):
        if self.depth is None or self.dets is None or self.done:
            return
        self.done = True
        depth = self.depth.astype(np.float32) * 0.001
        rows, cols = depth.shape
        print('depth image %dx%d' % (cols, rows))
        if not self.dets.detections:
            print('当前没有检测（先让目标进入画面）')
            raise SystemExit(0)
        for det in self.dets.detections[:3]:
            u0 = max(0, int(det.x_min))
            u1 = min(cols, int(det.x_max))
            v0 = max(0, int(det.y_min))
            v1 = min(rows, int(det.y_max))
            roi = depth[v0:v1, u0:u1]
            if roi.size == 0:
                print('%s 框越界' % det.class_name)
                continue
            valid = roi[(roi > 0.3) & (roi < 6.0)]
            print('%-12s track=%d conf=%.2f box=(%d,%d)-(%d,%d) 像素=%d '
                  '有效=%d (%.1f%%) 中位=%s'
                  % (det.class_name, det.track_id, det.confidence,
                     u0, v0, u1, v1, roi.size, valid.size,
                     100.0 * valid.size / max(roi.size, 1),
                     '%.2fm' % float(np.median(valid)) if valid.size else 'NA'))
            # 画面中心附近的深度分布，判断深度流本身是否正常
        center = depth[rows // 3:rows * 2 // 3, cols // 3:cols * 2 // 3]
        good = center[(center > 0.3) & (center < 6.0)]
        print('画面中心区域有效像素 %d/%d' % (good.size, center.size))
        raise SystemExit(0)


def main():
    rclpy.init()
    node = Probe()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
