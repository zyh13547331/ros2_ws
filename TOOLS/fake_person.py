#!/usr/bin/env python3
"""假 person 注入器：在没有人站到相机前时，验证「跟随链路」是否通。

它会以 10 Hz 在 /cerberus/detections 上发一条居中的人形框，
同时统计 /cmd_vel_follow（跟随节点输出）和 /cmd_vel_mux（仲裁后输出）的 max|vx|。

用途：区分两种"车不动"的原因
  A. 跟随逻辑/仲裁坏了  -> cmd_vel_follow 也是 0
  B. 只是画面里没人      -> cmd_vel_follow 有非零，说明链路正常

安全提示：必须在 follow 模式下才有输出，也就是说车会真的走。
        第一次跑请把车架空（轮子悬空），只让轮子转。

用法:
  python3 TOOLS/fake_person.py --seconds 6
  python3 TOOLS/fake_person.py --seconds 6 --box-scale 0.25
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

from cerberus_msgs.msg import Detection, DetectionArray, TaskStatus
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String


def _qos(depth=10):
    return QoSProfile(
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        durability=QoSDurabilityPolicy.VOLATILE,
    )


class FakePerson(Node):
    def __init__(self, args):
        super().__init__('fake_person_injector')
        self.args = args
        self.width = 640
        self.height = 480
        self.got_info = False

        self.pub = self.create_publisher(DetectionArray, args.topic, 10)
        self.create_subscription(CameraInfo, '/camera/color/camera_info',
                                 self._on_info, _qos(5))

        self.follow_vx = []
        self.mux_vx = []
        self.follow_wz = []
        self.state_text = ''
        self.mode = ''
        self.create_subscription(Twist, '/cmd_vel_follow',
                                 self._on_follow, 20)
        self.create_subscription(Twist, '/cmd_vel_mux',
                                 lambda m: self.mux_vx.append(abs(m.linear.x)), 20)
        self.create_subscription(String, '/cerberus/mode/state',
                                 lambda m: setattr(self, 'mode', str(m.data).strip().lower()), 10)
        self.create_subscription(TaskStatus, '/cerberus/task/status',
                                 self._on_status, 10)

        self.create_timer(0.1, self._tick)

    def _on_follow(self, msg):
        self.follow_vx.append(abs(msg.linear.x))
        self.follow_wz.append(abs(msg.angular.z))

    def _on_status(self, msg):
        # message 里跟着 "d=1.23m  b=+0.05rad  v=0.10 w=+0.03" 这类细节
        self.state_text = f'{msg.state}: {msg.message}'

    def _on_info(self, msg):
        if msg.width > 0 and msg.height > 0:
            self.width, self.height = int(msg.width), int(msg.height)
            self.got_info = True

    def _tick(self):
        d = Detection()
        d.class_id = 0
        d.class_name = 'person'
        d.confidence = 0.92
        w = self.width * self.args.box_scale
        h = self.height * self.args.box_scale * 2.0
        cx = self.width * 0.5
        bottom = self.height * 0.88
        d.x_min = float(cx - w / 2.0)
        d.x_max = float(cx + w / 2.0)
        d.y_min = float(bottom - h)
        d.y_max = float(bottom)
        d.track_id = 0
        d.vx_px = 0.0
        d.vy_px = 0.0

        # 注意：header 只在 DetectionArray 上，Detection 本身没有 header 字段。
        arr = DetectionArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.header.frame_id = 'camera_color_optical_frame'
        arr.detections = [d]
        self.pub.publish(arr)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=6.0)
    ap.add_argument('--topic', default='/cerberus/detections')
    ap.add_argument('--box-scale', type=float, default=0.22,
                    help='框宽占图宽比例，默认 0.22（人的正常占比约 0.2~0.35）')
    args = ap.parse_args()

    rclpy.init()
    node = FakePerson(args)
    deadline = time.time() + args.seconds
    try:
        while time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass

    f = node.follow_vx
    m = node.mux_vx
    fmax = max(f) if f else 0.0
    mmax = max(m) if m else 0.0
    wmax = max(node.follow_wz) if node.follow_wz else 0.0

    print()
    print(f'模式            : {node.mode or "(未收到)"}')
    print(f'图像尺寸        : {node.width}x{node.height}'
          f'{"（来自 camera_info）" if node.got_info else "（camera_info 没到，用默认值）"}')
    print(f'cmd_vel_follow  : {len(f)} 帧，max|vx| = {fmax:.3f} m/s，max|wz| = {wmax:.3f} rad/s')
    print(f'cmd_vel_mux     : {len(m)} 帧，max|vx| = {mmax:.3f} m/s')
    print(f'跟随节点状态    : {node.state_text or "(没收到 /cerberus/task/status)"}')
    print()

    if node.mode != 'follow':
        print(f'[跳过] 当前模式是 {node.mode or "未知"}，跟随节点不会发布。')
        print('       先把模式切到 follow（见 TOOLS/README.md 的 set_mode 用法）。')
    elif not f:
        print('[FAIL] /cmd_vel_follow 没有任何消息：跟随节点没在跑，或模式没切到 follow。')
    elif fmax < 0.01:
        print('[FAIL] 跟随节点收到假人但输出恒为 0：深度取值失败（框内没材料反射）')
        print('       或距离已在死区内。把车对着墙/椅子 1.5~2.5 m 再试。')
    elif not m:
        print('[FAIL] cmd_vel_follow 有输出但 cmd_vel_mux 没有：mode_manager 没订阅对话题。')
    elif mmax < 0.01:
        print('[FAIL] follow 在动但 mux 是 0：仲裁把 follow 挡掉了（检查 mode_manager 源表）。')
    else:
        print('[OK] 跟随链路完整：detections -> follow -> cmd_vel_follow -> mux。')
        print('     画面里没人时之所以不动，纯粹是因为没有 person 目标。')

    try:
        node.destroy_node()
        rclpy.shutdown()
    except Exception:
        pass


if __name__ == '__main__':
    main()
