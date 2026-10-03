import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from cerberus_msgs.msg import Detection, DetectionArray
from cerberus_msgs.srv import SetMode

from .ascend_infer import AscendInfer
from .postprocess import postprocess


class VisionNode(Node):
    def __init__(self):
        super().__init__('cerberus_vision')

        self.declare_parameter('model_path', '')
        self.declare_parameter('input_topic', '/image_raw')
        self.declare_parameter('infer_interval', 3)
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('iou_threshold', 0.45)
        self.declare_parameter('input_size', 640)
        self.declare_parameter('force_fp16', True)

        om_path = self.get_parameter('model_path').value
        input_topic = self.get_parameter('input_topic').value
        self.infer_interval = self.get_parameter('infer_interval').value
        self.conf_thres = self.get_parameter('confidence_threshold').value
        self.iou_thres = self.get_parameter('iou_threshold').value
        self.input_size = self.get_parameter('input_size').value
        self.force_fp16 = self.get_parameter('force_fp16').value

        if not om_path:
            raise RuntimeError('model_path parameter is empty')

        self.get_logger().info(f'Loading model: {om_path}')
        self.infer = AscendInfer(om_path)
        self.get_logger().info('Model loaded')

        self.bridge = CvBridge()
        self.frame_count = 0
        self.vision_enabled = True
        self.enable_classes = []

        self.sub = self.create_subscription(Image, input_topic, self.image_cb, 10)
        self.pub_det = self.create_publisher(DetectionArray, '/cerberus/detections', 10)
        self.pub_debug = self.create_publisher(Image, '/cerberus/vision/debug_image', 10)
        self.srv = self.create_service(SetMode, '/cerberus/vision/set_mode', self.set_mode_cb)

        self.get_logger().info('cerberus_vision started')

    def preprocess(self, cv_img):
        img = cv2.cvtColor(cv_img, cv2.COLOR_BGR2RGB)
        img = cv2.resize(img, (self.input_size, self.input_size))
        img = img.astype(np.float32) / 255.0
        img = img.transpose(2, 0, 1)
        img = np.expand_dims(img, 0)
        if self.infer.input_dtype == 1:      # FP16
            img = img.astype(np.float16)
        else:                                 # FP32
            img = img.astype(np.float32)
        return np.ascontiguousarray(img)

    def image_cb(self, msg):
        self.frame_count += 1
        if not self.vision_enabled:
            return
        if self.frame_count % self.infer_interval != 0:
            return

        cv_img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        orig_h, orig_w = cv_img.shape[:2]

        input_np = self.preprocess(cv_img)
        outputs = self.infer.infer(input_np)
        detections = postprocess(
            outputs[0],
            conf_thres=self.conf_thres,
            iou_thres=self.iou_thres,
            orig_w=orig_w, orig_h=orig_h,
            input_w=self.input_size, input_h=self.input_size,
        )

        det_array = DetectionArray()
        det_array.header = msg.header
        for d in detections:
            if self.enable_classes and d['class_name'] not in self.enable_classes:
                continue
            det = Detection()
            det.class_id = d['class_id']
            det.class_name = d['class_name']
            det.confidence = d['confidence']
            det.x_min = d['x_min']
            det.y_min = d['y_min']
            det.x_max = d['x_max']
            det.y_max = d['y_max']
            det_array.detections.append(det)
        self.pub_det.publish(det_array)

        debug_img = cv_img.copy()
        for d in detections:
            if self.enable_classes and d['class_name'] not in self.enable_classes:
                continue
            x1, y1 = int(d['x_min']), int(d['y_min'])
            x2, y2 = int(d['x_max']), int(d['y_max'])
            cv2.rectangle(debug_img, (x1, y1), (x2, y2), (0, 255, 0), 2)
            label = f"{d['class_name']} {d['confidence']:.2f}"
            cv2.putText(debug_img, label, (x1, max(y1 - 5, 10)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        debug_msg = self.bridge.cv2_to_imgmsg(debug_img, 'bgr8')
        debug_msg.header = msg.header
        self.pub_debug.publish(debug_msg)

    def set_mode_cb(self, request, response):
        self.vision_enabled = request.vision_enabled
        self.enable_classes = list(request.enable_classes)
        response.success = True
        response.message = f'enabled={self.vision_enabled}, classes={self.enable_classes}'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
