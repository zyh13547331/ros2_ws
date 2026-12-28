#!/usr/bin/env python3
"""sim_voice_text —— 文本注入替代真实语音节点（ASR/TTS/音频硬件）。

订阅 /sim/voice_input(std_msgs/String)，模拟 voice_control_node 的输出：
/cerberus/voice/text、/cerberus/voice/intent、/cerberus/voice/status、
/cerberus/voice/level，提供 /cerberus/voice/release_mic 服务。
"""
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool
from cerberus_msgs.srv import SetMode


DEFAULT_LOCAL_COMMANDS = json.dumps({
    '开始跟随': 'follow',
    '跟随': 'follow',
    '停下': 'idle',
    '停止': 'idle',
    '待命': 'idle',
}, ensure_ascii=False)


class SimVoiceText(Node):
    def __init__(self):
        super().__init__('sim_voice_text')
        self.declare_parameter('local_commands', DEFAULT_LOCAL_COMMANDS)
        self.declare_parameter('input_topic', '/sim/voice_input')
        self.declare_parameter('text_topic', '/cerberus/voice/text')
        self.declare_parameter('intent_topic', '/cerberus/voice/intent')
        self.declare_parameter('status_topic', '/cerberus/voice/status')
        self.declare_parameter('level_topic', '/cerberus/voice/level')
        self.declare_parameter('reply_topic', '/cerberus/voice/reply')
        self.declare_parameter('release_mic_service', '/cerberus/voice/release_mic')
        self.declare_parameter('mode_service', '/cerberus/mode/set_mode')

        raw = self.get_parameter('local_commands').value
        try:
            parsed = json.loads(raw) if isinstance(raw, str) else raw
        except Exception as exc:
            self.get_logger().warn(f'local_commands 解析失败，使用默认规则：{exc}')
            parsed = json.loads(DEFAULT_LOCAL_COMMANDS)
        self.local_commands = list(parsed.items()) if isinstance(parsed, dict) else []

        self.text_pub = self.create_publisher(String, self.get_parameter('text_topic').value, 10)
        self.intent_pub = self.create_publisher(String, self.get_parameter('intent_topic').value, 10)
        self.status_pub = self.create_publisher(String, self.get_parameter('status_topic').value, 10)
        self.level_pub = self.create_publisher(String, self.get_parameter('level_topic').value, 10)

        self.create_subscription(String, self.get_parameter('input_topic').value,
                                 self.on_input, 10)
        self.create_subscription(String, self.get_parameter('reply_topic').value,
                                 self.on_reply, 10)

        self.create_service(SetBool, self.get_parameter('release_mic_service').value,
                            self.on_release_mic)
        self.mode_cli = self.create_client(SetMode, self.get_parameter('mode_service').value)
        self.pending_modes = []
        self.create_timer(0.2, self.tick)
        self.get_logger().info(
            f'sim_voice_text ready commands={[k for k, _ in self.local_commands]}')

    def publish_status(self, state, text='', mode='', window=0.0):
        msg = String()
        msg.data = json.dumps({
            'state': state,
            'text': text,
            'mode': mode,
            'window': window,
            'ts': time.time(),
        }, ensure_ascii=False)
        self.status_pub.publish(msg)

    def tick(self):
        msg = String()
        msg.data = json.dumps({'rms': 0.05, 'peak': 0.1, 'dbfs': -20.0})
        self.level_pub.publish(msg)
        if self.pending_modes and self.mode_cli.service_is_ready():
            mode, heard = self.pending_modes.pop(0)
            self._send_mode(mode, heard)

    def on_release_mic(self, req, res):
        res.success = True
        res.message = '麦克风已释放' if req.data else '麦克风已交还'
        return res

    def match_local(self, text):
        # 精确短语匹配：避免「进入跟随」这类面向云端的自然语言误触发本地关键词
        for key, mode in self.local_commands:
            if key and key == text:
                return mode
        return None

    def request_mode(self, mode, heard):
        if not self.mode_cli.service_is_ready():
            self.pending_modes.append((mode, heard))
            self.get_logger().info(f'模式服务尚未就绪，排队等待（{heard} -> {mode}）')
            return
        self._send_mode(mode, heard)

    def _send_mode(self, mode, heard):
        req = SetMode.Request()
        req.mode = mode
        req.vision_enabled = True
        req.enable_classes = []
        fut = self.mode_cli.call_async(req)
        fut.add_done_callback(lambda f: self._on_mode_resp(mode, f))

    def _on_mode_resp(self, mode, fut):
        try:
            res = fut.result()
            if res is not None and res.success:
                self.get_logger().info(f'模式切换成功：{mode}（{res.message}）')
            else:
                self.get_logger().warn(
                    f'模式切换被拒（{mode}）：{None if res is None else res.message}')
        except Exception as exc:
            self.get_logger().warn(f'模式切换调用失败（{mode}）：{exc}')

    def on_input(self, msg):
        text = msg.data.strip()
        if not text:
            return
        out = String()
        out.data = text
        self.text_pub.publish(out)

        mode = self.match_local(text)
        if mode is not None:
            intent = String()
            intent.data = json.dumps({'text': text, 'mode': mode}, ensure_ascii=False)
            self.intent_pub.publish(intent)
            self.publish_status('cmd', text=text, mode=mode)
            self.request_mode(mode, text)
            return
        # 云端咨询：必须先开唤醒窗口，cloud_gateway 才会接受紧随其后的 consult
        self.publish_status('awake', window=6.0)
        self.publish_status('consult', text=text, window=6.0)

    def on_reply(self, msg):
        text = ''
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict):
                text = str(data.get('text', ''))
        except Exception:
            text = msg.data
        self.publish_status('speaking', text=text)
        self.publish_status('awake', window=6.0)


def main():
    rclpy.init()
    node = SimVoiceText()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
