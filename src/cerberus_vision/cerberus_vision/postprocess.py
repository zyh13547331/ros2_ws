import numpy as np
import cv2

# YOLOv8 COCO 预训练模型的类别编号到名称映射。
COCO_CLASSES = [
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck',
    'boat', 'traffic light', 'fire hydrant', 'stop sign', 'parking meter', 'bench',
    'bird', 'cat', 'dog', 'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra',
    'giraffe', 'backpack', 'umbrella', 'handbag', 'tie', 'suitcase', 'frisbee',
    'skis', 'snowboard', 'sports ball', 'kite', 'baseball bat', 'baseball glove',
    'skateboard', 'surfboard', 'tennis racket', 'bottle', 'wine glass', 'cup',
    'fork', 'knife', 'spoon', 'bowl', 'banana', 'apple', 'sandwich', 'orange',
    'broccoli', 'carrot', 'hot dog', 'pizza', 'donut', 'cake', 'chair', 'couch',
    'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse',
    'remote', 'keyboard', 'cell phone', 'microwave', 'oven', 'toaster', 'sink',
    'refrigerator', 'book', 'clock', 'vase', 'scissors', 'teddy bear', 'hair drier',
    'toothbrush'
]


def postprocess(output, conf_thres=0.5, iou_thres=0.45,
                orig_w=640, orig_h=640, input_w=640, input_h=640):
    """将 YOLOv8 模型输出转换为检测列表。

    先统一输出张量方向并选择最高分类置信度，再应用置信度阈值和 NMS；
    最终返回类别、置信度及原始图像像素坐标组成的字典列表。
    """
    pred = output
    # 去掉单张图像的批次维度；模型输出若为 [84, 候选框数]，
    # 则转为每行代表一个候选框的 [候选框数, 84]。
    if pred.ndim == 3:
        pred = pred[0]
    if pred.shape[0] == 84:
        pred = pred.T

    # YOLOv8 COCO 输出的前四项为边界框中心点及宽高，
    # 后续各项为类别分数（本模型共 80 个 COCO 类别）。
    boxes = pred[:, :4].astype(np.float32)
    scores = pred[:, 4:].astype(np.float32)

    class_ids = np.argmax(scores, axis=1)
    confidences = np.max(scores, axis=1)

    # 对每个候选框取分数最高的类别；低于阈值的候选框不进入 NMS。
    mask = confidences > conf_thres
    boxes = boxes[mask]
    confidences = confidences[mask]
    class_ids = class_ids[mask]

    if len(boxes) == 0:
        return []

    x_min = boxes[:, 0] - boxes[:, 2] / 2
    y_min = boxes[:, 1] - boxes[:, 3] / 2
    w = boxes[:, 2]
    h = boxes[:, 3]

    # 将中心点坐标和宽高转换为左上角加宽高的格式，
    # 再用 NMS 按 IoU 阈值去除同一目标的重复框。
    nms_boxes = np.stack([x_min, y_min, w, h], axis=1).tolist()
    indices = cv2.dnn.NMSBoxes(nms_boxes, confidences.tolist(),
                                conf_thres, iou_thres)

    results = []
    if len(indices) > 0:
        for idx in indices.flatten():
            # 模型输入经过缩放后，按宽高比例分别映射回相机原始图像坐标。
            x1 = float(x_min[idx]) * orig_w / input_w
            y1 = float(y_min[idx]) * orig_h / input_h
            x2 = float(x_min[idx] + w[idx]) * orig_w / input_w
            y2 = float(y_min[idx] + h[idx]) * orig_h / input_h
            cid = int(class_ids[idx])
            results.append({
                'class_id': cid,
                'class_name': COCO_CLASSES[cid] if cid < len(COCO_CLASSES) else str(cid),
                'confidence': float(confidences[idx]),
                'x_min': x1, 'y_min': y1, 'x_max': x2, 'y_max': y2
            })
    return results
