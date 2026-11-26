#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ByteTrack 跟踪节点：给 vision_node 的检测框分配稳定的 track_id。

职责边界（只做一件事）：
  - 不做检测（cerberus_vision/vision_node 做）
  - 不做 3D 投影 / 避障（semantic_projection_node、Nav2 做）
  - 只做：检测框 <-> 轨迹的关联，输出带 track_id 的同一份检测

数据流：
  /cerberus/detections  (无 track_id)
        -> 本节点 -> /cerberus/tracks (同一 DetectionArray，多了 track_id/vx_px/vy_px)

为什么用 supervision 的 ByteTrack：
  它是官方移植（两阶段关联：高分框先 IoU 匹配，低分框再补一轮），
  纯 numpy + scipy 实现，没有 torch 依赖，板子上 pip 一个 wheel 就能跑。
  自己复现要写卡尔曼状态机、track buffer、二次关联，200 行起，
  而且最容易出问题的「遮挡后 ID 抖动」正是 ByteTrack 的核心设计目标。

依赖（板上已装，装的时候必须 --no-deps）：
  pip3 install --no-cache-dir --no-deps supervision==0.22.0
  pip3 install --no-cache-dir defusedxml   # 0.22 导入时要它
  为什么钉 0.22.0：节点用的是新关键字（track_activation_threshold /
  lost_track_buffer / minimum_matching_threshold），0.18 还是旧名；
  再往上（≥0.25）会依赖 deprecate 包，它在板子 Python 3.10 上构建失败。
  --no-deps 是因为 numpy/scipy/matplotlib 板上已有，让 pip 自己解析会去动
  ROS 侧的库。

关于速度：
  ByteTrack 的卡尔曼状态是像素系 (x, y, a, h)，它的预测只用于
  「把框外推到本帧，好跟下一轮低分框算 IoU」。所以这里输出的 vx_px/vy_px
  只是像素速度，仅供观察和丢帧判据；米制恒速外推在
  semantic_projection_node 里用深度反投影后的 3D 位置算。
"""

import warnings

import numpy as np
import rclpy
from rclpy.node import Node

from cerberus_msgs.msg import Detection, DetectionArray

try:  # 依赖缺失时给一句可执行的修复命令，而不是抛 import 栈
    with warnings.catch_warnings():
        # 0.28+ 对 ByteTrack 打 FutureWarning（0.31 移除），噪音无用
        warnings.simplefilter('ignore')
        import supervision as sv
except ImportError:  # pragma: no cover
    sv = None


def _iou(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """逐对 IoU：(N,4) x (M,4) -> (N,M)。任一为空时返回相应形状的 0 矩阵。"""
    if a.shape[0] == 0 or b.shape[0] == 0:
        return np.zeros((a.shape[0], b.shape[0]), dtype=np.float32)
    lt = np.maximum(a[:, None, :2], b[None, :, :2])
    rb = np.minimum(a[:, None, 2:], b[None, :, 2:])
    wh = np.clip(rb - lt, 0.0, None)
    inter = wh[:, :, 0] * wh[:, :, 1]
    area_a = np.clip(a[:, 2] - a[:, 0], 0.0, None) * np.clip(
        a[:, 3] - a[:, 1], 0.0, None)
    area_b = np.clip(b[:, 2] - b[:, 0], 0.0, None) * np.clip(
        b[:, 3] - b[:, 1], 0.0, None)
    union = area_a[:, None] + area_b[None, :] - inter
    return np.where(union > 0.0, inter / np.maximum(union, 1e-6), 0.0).astype(
        np.float32)


class ByteTrackerNode(Node):
    def __init__(self):
        super().__init__('byte_tracker')

        self.detections_topic = self.declare_parameter(
            'detections_topic', '/cerberus/detections').value
        self.tracks_topic = self.declare_parameter(
            'tracks_topic', '/cerberus/tracks').value

        self.track_activation_threshold = float(self.declare_parameter(
            'track_activation_threshold', 0.35).value)
        self.lost_track_buffer = int(self.declare_parameter(
            'lost_track_buffer', 30).value)
        self.minimum_matching_threshold = float(self.declare_parameter(
            'minimum_matching_threshold', 0.80).value)
        # ByteTrack 内部 max_time_lost = frame_rate/30 * lost_track_buffer。
        # 必须填【实际推理帧率】而不是相机帧率：填小了轨迹丢得太快
        # （人转身一次就换 ID），填大了旧轨迹赖着不走（ID 串人）。
        # vision_node 的 infer_interval 默认 3 -> 实测 10~15Hz，取 12。
        self.frame_rate = float(self.declare_parameter(
            'frame_rate', 12.0).value)

        # 最近匹配的最小 IoU：低于它就不认这条轨迹（宁可给 0 也不要错 ID）
        self.match_iou = float(self.declare_parameter('match_iou', 0.20).value)
        self.velocity_alpha = float(self.declare_parameter(
            'velocity_alpha', 0.50).value)
        self.velocity_clip = float(self.declare_parameter(
            'velocity_clip', 4000.0).value)

        if self.frame_rate <= 0.0:
            raise ValueError('frame_rate must be positive')
        if not 0.0 <= self.velocity_alpha <= 1.0:
            raise ValueError('velocity_alpha must be within [0, 1]')

        self._tracker = None
        self._make_tracker()
        # track_id -> (stamp, cx, cy, vx_px, vy_px)
        self._motion = {}
        self._frames = 0
        self._empty_frames = 0

        self.create_subscription(
            DetectionArray, self.detections_topic, self._on_detections, 10)
        self.publisher = self.create_publisher(
            DetectionArray, self.tracks_topic, 10)

        self.get_logger().info(
            'ByteTrack ready (supervision %s): %s -> %s  rate=%.0fHz '
            'activate=%.2f buffer=%d match_iou=%.2f'
            % (getattr(sv, '__version__', '?'), self.detections_topic,
               self.tracks_topic, self.frame_rate,
               self.track_activation_threshold, self.lost_track_buffer,
               self.match_iou))

    # ------------------------------------------------------------------ 工具

    def _make_tracker(self):
        """新建跟踪器。空输入超过 lost_track_buffer 帧后重建，清掉幽灵轨迹。"""
        self._tracker = sv.ByteTrack(
            track_activation_threshold=self.track_activation_threshold,
            lost_track_buffer=self.lost_track_buffer,
            minimum_matching_threshold=self.minimum_matching_threshold,
            frame_rate=self.frame_rate,
        )

    def _stamp_seconds(self, stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def _update_motion(self, track_id, stamp_s, cx, cy):
        """像素速度：框中心差分 + 一阶低通。track_id 变了就是新目标，重新起算。"""
        previous = self._motion.get(track_id)
        vx = vy = 0.0
        if previous is not None:
            last_stamp, last_cx, last_cy, last_vx, last_vy = previous
            dt = stamp_s - last_stamp
            if 1e-3 < dt < 1.0:
                limit = self.velocity_clip
                measured_x = float(np.clip((cx - last_cx) / dt, -limit, limit))
                measured_y = float(np.clip((cy - last_cy) / dt, -limit, limit))
                alpha = self.velocity_alpha
                vx = last_vx + alpha * (measured_x - last_vx)
                vy = last_vy + alpha * (measured_y - last_vy)
        self._motion[track_id] = (stamp_s, cx, cy, vx, vy)
        return vx, vy

    # ------------------------------------------------------------------ 回调

    def _on_detections(self, message: DetectionArray):
        self._frames += 1
        stamp_s = self._stamp_seconds(message.header.stamp)
        raw = list(message.detections)

        output = DetectionArray()
        output.header = message.header

        if not raw:
            self._empty_frames += 1
            # 关键：空帧也要喂给跟踪器，否则轨迹永远不老死，
            # 人走了再回来会被匹配到同一条旧轨迹（时间跨度几十秒，
            # 卡尔曼状态早已外推到离谱的位置）。
            self._feed_empty()
            if self._frames % 30 == 0:
                self.get_logger().debug(
                    'byte_tracker: 连续 %d 帧无检测，轨迹已空'
                    % self._empty_frames)
            self.publisher.publish(output)
            return

        self._empty_frames = 0

        xyxy = np.array(
            [[d.x_min, d.y_min, d.x_max, d.y_max] for d in raw],
            dtype=np.float32)
        confidence = np.array([d.confidence for d in raw], dtype=np.float32)
        class_id = np.array([int(d.class_id) for d in raw], dtype=np.int64)

        tracks = self._tracker.update_with_detections(
            sv.Detections(xyxy=xyxy, confidence=confidence, class_id=class_id))

        track_boxes = np.asarray(tracks.xyxy, dtype=np.float32).reshape(-1, 4)
        track_ids = tracks.tracker_id
        if track_ids is None:
            track_ids = [None] * track_boxes.shape[0]
        track_ids = list(track_ids)

        # 关联回输入框：ByteTrack 返回的是【卡尔曼平滑后】的框，顺序和数量
        # 都不保证与输入一致（未激活的低分框不会出现在输出里），
        # 所以用 IoU 反查，而不是按下标硬对应。
        overlaps = _iou(xyxy, track_boxes)
        assigned = 0
        activated = set()
        for index, detection in enumerate(raw):
            item = Detection()
            item.class_id = detection.class_id
            item.class_name = detection.class_name
            item.confidence = detection.confidence
            item.x_min = detection.x_min
            item.y_min = detection.y_min
            item.x_max = detection.x_max
            item.y_max = detection.y_max
            item.track_id = 0
            item.vx_px = 0.0
            item.vy_px = 0.0

            if overlaps.shape[1] > 0:
                column = int(np.argmax(overlaps[index]))
                track_id = track_ids[column]
                if (overlaps[index, column] >= self.match_iou
                        and track_id is not None):
                    track_id = int(track_id)
                    box = track_boxes[column]
                    vx, vy = self._update_motion(
                        track_id, stamp_s,
                        0.5 * float(box[0] + box[2]),
                        0.5 * float(box[1] + box[3]))
                    item.track_id = track_id
                    item.vx_px = float(vx)
                    item.vy_px = float(vy)
                    activated.add(track_id)
                    assigned += 1
            output.detections.append(item)

        # 清掉已经死掉的轨迹的运动缓存（不在本轮激活集合里且超过 2s 没更新）
        for track_id in list(self._motion):
            last_stamp = self._motion[track_id][0]
            if track_id not in activated and stamp_s - last_stamp > 2.0:
                del self._motion[track_id]

        self.publisher.publish(output)

        if self._frames % 60 == 0:
            self.get_logger().info(
                'byte_tracker: %d 检测 / %d 已关联 / %d 条轨迹'
                % (len(raw), assigned, len(self._motion)))

    def _feed_empty(self):
        try:
            self._tracker.update_with_detections(sv.Detections.empty())
        except Exception:  # noqa: BLE001 - 空输入在各版本行为不一致
            # 某些版本对空 Detections 会抛异常（内部 reshape 失败）。
            # 这时直接重建跟踪器：效果等价于所有轨迹过期。
            self._make_tracker()
            self._motion.clear()


def main(args=None):
    if sv is None:
        raise SystemExit(
            'byte_tracker: 缺少 supervision。请在板子上执行\n'
            '  pip3 install --no-cache-dir --no-deps supervision==0.22.0\n'
            '  pip3 install --no-cache-dir defusedxml')
    rclpy.init(args=args)
    node = ByteTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
