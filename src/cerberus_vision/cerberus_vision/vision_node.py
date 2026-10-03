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
    """YOLO 视觉 ROS 2 节点。

    订阅相机图像，按配置的帧间隔执行 Ascend 推理，
    发布结构化检测结果和叠加检测框的调试图像。
    """

    def __init__(self):
        super().__init__('cerberus_vision')

        # 声明模型位置、相机输入话题、跳帧间隔、检测阈值和输入尺寸等参数。
        # 启动文件或 ROS 参数服务可在节点启动时配置这些选项。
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

        # 初始化 Ascend 推理器并加载 OM 模型。模型路径未配置或加载失败时，
        # 节点无法工作，因此在启动阶段明确报错。
        self.get_logger().info(f'Loading model: {om_path}')
        self.infer = AscendInfer(om_path)
        self.get_logger().info('Model loaded')

        self.bridge = CvBridge()
        # 视觉开关和类别过滤条件由 set_mode 服务更新。
        self.frame_count = 0
        self.vision_enabled = True
        self.enable_classes = []

        # 输入为 sensor_msgs/Image；detections 是自定义检测消息，
        # debug_image 是叠加了类别、置信度和边界框的普通图像。
        self.sub = self.create_subscription(Image, input_topic, self.image_cb, 10)
        self.pub_det = self.create_publisher(DetectionArray, '/cerberus/detections', 10)
        self.pub_debug = self.create_publisher(Image, '/cerberus/vision/debug_image', 10)
        self.srv = self.create_service(SetMode, '/cerberus/vision/set_mode', self.set_mode_cb)

        self.get_logger().info('cerberus_vision started')

    def preprocess(self, cv_img):
        """把 OpenCV 图像转换为模型输入张量。

        处理步骤：BGR 转 RGB、缩放到模型输入尺寸、像素归一化到 [0, 1]，
        再整理为带批次维度的 NCHW 布局，并匹配模型输入精度。
        """
        img = cv2.cvtColor(cv_img, cv2.COLOR_BGR2RGB)
        img = cv2.resize(img, (self.input_size, self.input_size))
        img = img.astype(np.float32) / 255.0
        img = img.transpose(2, 0, 1)
        img = np.expand_dims(img, 0)
        # 输入精度须与 OM 模型声明的输入数据类型一致。
        if self.infer.input_dtype == 1:
            img = img.astype(np.float16)
        else:
            img = img.astype(np.float32)
        return np.ascontiguousarray(img)

    def image_cb(self, msg):
        """相机图像回调：预处理、推理、后处理并发布结果。"""
        self.frame_count += 1
        if not self.vision_enabled:
            return
        # infer_interval 大于 1 时跳过部分帧，以降低设备推理负载。
        if self.frame_count % self.infer_interval != 0:
            return

        # 将 ROS 图像转换为 OpenCV 的 BGR 格式；保存原始宽高，
        # 后处理会用它们把模型输入尺寸上的边界框换算回相机图像坐标。
        cv_img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        orig_h, orig_w = cv_img.shape[:2]

        # AscendInfer 返回模型原始输出；postprocess 负责置信度过滤、
        # 非极大值抑制及类别和边界框解码。
        input_np = self.preprocess(cv_img)
        outputs = self.infer.infer(input_np)
        detections = postprocess(
            outputs[0],
            conf_thres=self.conf_thres,
            iou_thres=self.iou_thres,
            orig_w=orig_w, orig_h=orig_h,
            input_w=self.input_size, input_h=self.input_size,
        )

        # 每个检测项包含类别编号/名称、置信度和像素边界框；
        # 数组消息沿用相机图像的 Header，便于下游按时间戳同步数据。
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

        # 将通过类别过滤的检测框绘制在原始图像上。
        # 该话题用于 rqt_image_view 等工具检查视觉效果，不代替检测消息。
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
        """处理工作模式服务请求。

        vision_enabled 为 false 时暂停图像推理；
        enable_classes 非空时只保留列表中的类别，空列表表示不过滤类别。
        """
        self.vision_enabled = request.vision_enabled
        self.enable_classes = list(request.enable_classes)
        response.success = True
        response.message = f'enabled={self.vision_enabled}, classes={self.enable_classes}'
        return response


def main(args=None):
    """初始化 ROS 2 并运行节点；收到键盘中断后销毁节点并关闭 ROS。"""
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
