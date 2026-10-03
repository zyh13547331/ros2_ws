import numpy as np
import cv2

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
    pred = output
    if pred.ndim == 3:
        pred = pred[0]
    if pred.shape[0] == 84:
        pred = pred.T

    boxes = pred[:, :4].astype(np.float32)
    scores = pred[:, 4:].astype(np.float32)

    class_ids = np.argmax(scores, axis=1)
    confidences = np.max(scores, axis=1)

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

    nms_boxes = np.stack([x_min, y_min, w, h], axis=1).tolist()
    indices = cv2.dnn.NMSBoxes(nms_boxes, confidences.tolist(),
                                conf_thres, iou_thres)

    results = []
    if len(indices) > 0:
        for idx in indices.flatten():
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
