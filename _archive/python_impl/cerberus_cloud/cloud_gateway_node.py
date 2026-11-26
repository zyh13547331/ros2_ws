#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""云端咨询网关：唤醒窗口内的非指令文本 -> 云端商品 API -> 回复文本+语音。

职责边界（和语音节点一样刻意收窄）：
  * 只做转发与兜底，不存商品、不检索、不算——那些全在云端（老板的电脑）。
  * 切模式/急停等安全链路与本节点无关，本节点挂掉车照常工作。
  * 断网/超时 -> 播本地 offline.wav（"网络开小差了"），回复话题发兜底文案。

链路：
  /cerberus/voice/status  {"state":"awake|cmd|idle|consult","text":..,...}
      awake  -> 开咨询窗口（记 deadline），起新 session
      cmd/idle -> 关窗
      consult -> 窗口内才处理：POST {cloud_url}/ask
  /cerberus/voice/reply   {"text":..,"source":"cloud|offline","audio":bool}
      -> remote_bridge 转 voice_reply 事件（网页气泡）
      -> 有音频字段则 base64 解码 aplay 播放；否则播文本由云端 TTS 的 mp3 走 audio

线程：HTTP（最长 timeout_s）和 aplay 都放 worker 线程——executor 回调里
阻塞会把 status 消费卡住，窗口状态就乱了。窗口内连续多句只处理最新一句
（pending 槽位覆盖），旧问题客人自己会再问。
"""

import base64
import json
import os
import queue
import subprocess
import threading
import time
import uuid

import rclpy
from rclpy.node import Node
import requests

from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String
from std_srvs.srv import SetBool


class CloudGatewayNode(Node):

    def __init__(self):
        super().__init__('cloud_gateway')
        self.cloud_url = (self.declare_parameter(
            'cloud_url', 'http://100.120.141.51:8300').value or '').rstrip('/')
        self.timeout_s = float(self.declare_parameter('timeout_s', 6.0).value)
        self.robot_id = self.declare_parameter('robot_id', 'cerberus_01').value
        # 一次唤醒 = 一个会话；超过 session_ttl 没说话，下次唤醒换新 session
        self.session_ttl = float(self.declare_parameter('session_ttl', 120.0).value)
        self.playback_device = self.declare_parameter(
            'playback_device', 'plughw:0,0').value
        self.offline_wav = self.declare_parameter(
            'offline_wav', 'media/offline.wav').value
        self.enabled = bool(self.declare_parameter('enabled', True).value)
        # 网页人工播报：面板输入文字 -> /cerberus/voice/say -> 本地 TTS 播报。
        # voice: edge-tts（需联网，音质好）；espeak: 纯离线，机器味重但断网可用。
        # 置空 = 关闭网页播报（网页会收到 NOT_READY）。
        self.say_topic = str(self.declare_parameter(
            'say_topic', '/cerberus/voice/say').value).strip()
        self.tts_engine = str(self.declare_parameter(
            'tts_engine', 'edge-tts').value).strip().lower()
        self.tts_voice = str(self.declare_parameter(
            'tts_voice', 'zh-CN-XiaoxiaoNeural').value).strip()
        self.tts_timeout = float(self.declare_parameter(
            'tts_timeout', 15.0).value)
        # 播报音量（dB，作用在 TTS 生成的 wav 上）。voicehat 没有 mixer，
        # 只能靠软件增益；edge-tts 输出本身已经接近满量程，默认不再加。
        self.say_gain_db = float(self.declare_parameter(
            'say_gain_db', 0.0).value)
        # 半双工借麦克风：播报前调 voice 节点的 SetBool 服务让它释放录音设备。
        # 置空 = 不协调（全双工模式，或不想为播报停采集）。
        self.release_mic_service = str(self.declare_parameter(
            'release_mic_service', '/cerberus/voice/release_mic').value).strip()

        if not self.enabled:
            self.get_logger().info('cloud gateway disabled（enabled=false，直接退出）')
            raise SystemExit(0)

        # 兜底语音路径：相对路径按包 share 解析
        path = self.offline_wav
        if not os.path.isabs(path):
            try:
                path = os.path.join(
                    get_package_share_directory('cerberus_cloud'), path)
            except Exception:
                pass
        self.offline_path = path if os.path.exists(path) else ''
        if not self.offline_path:
            self.get_logger().warn(f'兜底语音不存在：{self.offline_wav}（断网时只发文本）')

        self._window_open = False
        self._window_deadline = 0.0
        self._session = ''
        self._session_last = 0.0
        self._lock = threading.Lock()
        self._pending = None            # 最新一条待处理问题（槽位覆盖）
        self._wake = threading.Condition()
        # 播报串行化：consult 回复和网页人工播报是两条独立线程，同时 aplay
        # 会互相抢占 I2S 时钟（实测表现为后开的那条直接 hw_params 失败，
        # 或者两条都被截断）。锁住整个「合成+播放」，让后到的排队等前一条放完。
        self._play_lock = threading.Lock()
        threading.Thread(target=self._worker, daemon=True).start()

        self.create_subscription(String, '/cerberus/voice/status', self._on_status, 10)
        self.reply_pub = self.create_publisher(String, '/cerberus/voice/reply', 10)
        # 半双工借麦克风客户端（voice 节点的 SetBool 服务）
        self._release_client = self.create_client(
            SetBool, self.release_mic_service) if self.release_mic_service else None
        # 网页人工播报入口。播报也在 worker 线程做（TTS + aplay 加起来几秒，
        # 不能在 executor 回调里阻塞，否则 consult 消费会被卡住）。
        self._say_queue = queue.Queue()
        if self.say_topic:
            self.create_subscription(String, self.say_topic, self._on_say, 10)
            threading.Thread(target=self._say_worker, daemon=True).start()
        self.create_timer(1.0, self._watchdog)

        self.get_logger().info(
            f'cloud gateway started: api={self.cloud_url or "(未配置)"} '
            f'timeout={self.timeout_s}s offline_wav={self.offline_path or "(无)"}')

    # ------------------------------------------------------------------ 窗口状态

    def _on_status(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        state = str(data.get('state', ''))
        text = str(data.get('text', '')).strip()
        now = time.monotonic()
        if state == 'awake':
            self._window_open = True
            window = float(data.get('window', 6.0) or 6.0)
            self._window_deadline = now + window + 2.0   # 比节点窗口略宽，防边界丢句
            # 会话：距上次提问太久则换新 session（云端按 session 记多轮）
            if now - self._session_last > self.session_ttl or not self._session:
                self._session = uuid.uuid4().hex[:12]
        elif state in ('cmd', 'idle'):
            self._window_open = False
        elif state == 'consult' and text:
            if not self._window_open or not self.cloud_url:
                return
            with self._wake:
                self._pending = text
                self._wake.notify()
            self._session_last = now

    def _watchdog(self):
        # 节点侧超时发 idle 之前，这里先按 deadline 兜底关窗（节点挂了也不悬着）
        if self._window_open and time.monotonic() > self._window_deadline:
            self._window_open = False

    # ------------------------------------------------------------------ 网页人工播报

    def _on_say(self, msg):
        """网页发来的播报文本：只入队，合成+播放交给 worker。"""
        text = str(msg.data).strip()
        if not text:
            return
        if self._say_queue.qsize() > 4:
            # 连续点发送会把队列堆满，老的播报已经没意义了，丢掉最旧的
            try:
                self._say_queue.get_nowait()
            except queue.Empty:
                pass
        self._say_queue.put(text)

    def _say_worker(self):
        while True:
            text = self._say_queue.get()
            try:
                self._say_text(text)
            except Exception as exc:            # noqa: BLE001
                self.get_logger().warn(f'网页播报失败：{exc}')

    def _say_text(self, text):
        """TTS 合成 -> 播放 -> 发 reply 事件（网页能听到自己说了什么）。"""
        with self._play_lock:
            wav = self._tts_wav(text)
            if not wav:
                # 合成失败也要让网页看到，否则操作员以为按了没反应
                self._publish_reply(text, 'web-tts-failed', False)
                return
            self._acquire_mic()
            try:
                played = self._aplay(wav, wav=True)
            finally:
                self._release_mic()
        self._publish_reply(text, 'web', played)

    def _tts_wav(self, text):
        """把文本合成成 16k/mono wav，返回路径；失败返回空串。

        两个后端：
          edge-tts —— 需要联网，中文自然，日常首选。
          espeak-ng —— 纯本地，断网兜底，机器味重但听得清。
        edge-tts 失败（无网/DNS/服务不可用）自动降级到 espeak-ng。
        """
        mp3 = '/tmp/web_say.mp3'
        wav = '/tmp/web_say_16k.wav'
        for stale in (mp3, wav):
            try:
                os.remove(stale)
            except OSError:
                pass

        errors = []
        src = ''
        if self.tts_engine in ('edge-tts', 'edge', 'auto'):
            src = self._tts_edge(text, mp3)
            if not src:
                errors.append('edge-tts')
        if not src and self.tts_engine in ('espeak', 'espeak-ng', 'auto',
                                           'edge-tts', 'edge'):
            src = self._tts_espeak(text)
            if not src:
                errors.append('espeak-ng')
        if not src:
            self.get_logger().warn(
                f'TTS 合成失败（{"/".join(errors) or "未配置引擎"}）：{text[:40]}')
            return ''

        # 统一转 16k/mono——voicehat 只吃这个格式，且 aplay 直连 plughw
        # 时由 plug 层做转换会产生额外延迟，不如自己先转好。
        gain = f'volume={self.say_gain_db}dB,' if self.say_gain_db else ''
        r = self._run_ffmpeg([
            '-i', src, '-af', f'{gain}aresample=16000', '-ac', '1', wav])
        if r != 0:
            self.get_logger().warn(f'ffmpeg 归一化失败({r})，直接播原文件')
            return src
        return wav

    def _tts_edge(self, text, out_path):
        """edge-tts 合成到 mp3；成功返回路径。"""
        try:
            r = subprocess.run(
                ['python3', '-m', 'edge_tts', '--voice', self.tts_voice,
                 '--text', text, '--write-media', out_path],
                capture_output=True, timeout=self.tts_timeout)
        except FileNotFoundError:
            self.get_logger().warn('edge-tts 未安装（pip3 install edge-tts）')
            return ''
        except subprocess.TimeoutExpired:
            self.get_logger().warn(f'edge-tts 超时（{self.tts_timeout}s）')
            return ''
        if r.returncode != 0 or not os.path.exists(out_path) \
                or os.path.getsize(out_path) == 0:
            self.get_logger().warn(
                f'edge-tts 失败({r.returncode})：'
                f'{r.stderr.decode("utf8", "replace")[:200]}')
            return ''
        return out_path

    def _tts_espeak(self, text):
        """espeak-ng 离线合成到 wav；成功返回路径。"""
        out = '/tmp/web_say_espeak.wav'
        for cmd in (['espeak-ng', '-v', 'zh', '-s', '160', text, '-w', out],
                    ['espeak', '-v', 'zh', '-s', '160', text, '-w', out]):
            try:
                r = subprocess.run(cmd, capture_output=True, timeout=10)
            except FileNotFoundError:
                continue
            except subprocess.TimeoutExpired:
                continue
            if r.returncode == 0 and os.path.exists(out) \
                    and os.path.getsize(out) > 0:
                return out
        self.get_logger().warn('espeak-ng 未安装，离线播报不可用')
        return ''

    @staticmethod
    def _run_ffmpeg(args):
        try:
            return subprocess.run(
                ['ffmpeg', '-y', '-loglevel', 'error'] + args,
                capture_output=True, timeout=20).returncode
        except (FileNotFoundError, subprocess.TimeoutExpired):
            return -1

    # ------------------------------------------------------------------ worker

    def _worker(self):
        while True:
            with self._wake:
                while self._pending is None:
                    self._wake.wait()
                question, self._pending = self._pending, None
            try:
                self._ask_cloud(question)
            except Exception as exc:            # noqa: BLE001 - 任何异常走兜底
                self.get_logger().warn(f'云端询问失败：{exc}')
                self._fallback()

    def _ask_cloud(self, question):
        body = {'robot_id': self.robot_id, 'session': self._session, 'text': question}
        resp = requests.post(f'{self.cloud_url}/ask', json=body,
                             timeout=self.timeout_s)
        resp.raise_for_status()
        data = resp.json()
        reply = str(data.get('reply', '')).strip()
        if not reply:
            self._fallback()
            return
        played = False
        audio = data.get('audio')
        if audio:
            # 与网页人工播报共用一把锁：两条线程同时开 ALSA 放音流会互相
            # 抢 I2S 时钟，后开的那条 hw_params 直接失败。
            with self._play_lock:
                self._acquire_mic()
                try:
                    played = self._play_b64(audio, data.get('audio_fmt', 'wav'))
                finally:
                    self._release_mic()
        self._publish_reply(reply, 'cloud', played)

    def _fallback(self):
        with self._play_lock:
            self._acquire_mic()
            try:
                played = self._play_file(self.offline_path)
            finally:
                self._release_mic()
        self._publish_reply('网络开小差了，稍后再问一次吧', 'offline', played)

    # ------------------------------------------------------------------ 播放/发布

    def _play_b64(self, b64, fmt):
        suffix = '.mp3' if fmt == 'mp3' else '.wav'
        tmp = f'/tmp/cloud_reply{suffix}'
        try:
            with open(tmp, 'wb') as f:
                f.write(base64.b64decode(b64))
        except Exception as exc:                # noqa: BLE001
            self.get_logger().warn(f'云端音频 base64 解码失败：{exc}')
            return False
        return self._aplay(tmp, wav=(suffix == '.wav'))

    def _play_file(self, path):
        if not path:
            return False
        return self._aplay(path, wav=True)

    def _aplay(self, path, wav=True):
        # 直接 aplay 只吃 wav；mp3 先 ffmpeg 转 16k 单声道。
        # 设备/格式坑同 cerberus_voice：plughw 直连、播完进程必须退出。
        # 每一处失败都单独记 WARN：不记的话现场只能看到「没播」，分不清是
        # ffmpeg 缺失、格式不对还是设备被占。
        play_path = path
        if not wav:
            conv = '/tmp/cloud_reply_16k.wav'
            try:
                r = subprocess.run(
                    ['ffmpeg', '-y', '-loglevel', 'error', '-i', path,
                     '-ar', '16000', '-ac', '1', conv],
                    capture_output=True, timeout=10)
            except FileNotFoundError:
                self.get_logger().warn('ffmpeg 未安装，云端 mp3 无法播放')
                return False
            except subprocess.TimeoutExpired:
                self.get_logger().warn('ffmpeg 转码超时（音频过大？）')
                return False
            if r.returncode != 0:
                self.get_logger().warn(
                    f'ffmpeg 转码失败({r.returncode})：'
                    f'{r.stderr.decode("utf8", "replace")[:200]}')
                return False
            play_path = conv
        try:
            r = subprocess.run(['aplay', '-D', self.playback_device, play_path],
                               capture_output=True, timeout=60)
        except FileNotFoundError:
            self.get_logger().warn('aplay 未安装，无法播报')
            return False
        except subprocess.TimeoutExpired:
            self.get_logger().warn('aplay 播放超时（60s）')
            return False
        if r.returncode != 0:
            self.get_logger().warn(
                f'aplay 播放失败({r.returncode}) device={self.playback_device}：'
                f'{r.stderr.decode("utf8", "replace")[:200]}')
            return False
        return True

    # ------------------------------------------------------------------ 半双工借麦克风

    def _acquire_mic(self):
        """半双工：播报前请语音节点让出麦克风。返回 True=拿到了（可以播）。

        全双工（voice 节点 half_duplex=false）或服务不在时直接放行——
        此时 aplay 会和录音抢 I2S 时钟，但那是配置问题，不该让播报完全不可用。
        """
        if self._release_client and not self._release_client.service_is_ready():
            return True
        try:
            resp = self._call_release(True)
        except Exception as exc:                # noqa: BLE001
            self.get_logger().warn(f'请求麦克风失败，继续播报：{exc}')
            return True
        if resp is None:
            return True
        if not resp.success:
            self.get_logger().warn(f'麦克风未释放（{resp.message}），仍尝试播放')
        return True

    def _release_mic(self):
        """播报结束，把麦克风还给语音节点。失败只记日志，不影响下次。"""
        if self._release_client is None or not self._release_client.service_is_ready():
            return
        try:
            self._call_release(False)
        except Exception as exc:                # noqa: BLE001
            self.get_logger().warn(f'交还麦克风失败：{exc}')

    def _call_release(self, hold, timeout=8.0):
        """同步调用 SetBool 服务。rclpy 服务调用是 future，这里轮询等结果。

        节点是单线程 executor（main 里 spin），在 worker 线程里调服务没问题；
        但**不能**在 executor 回调线程里等，否则自己等自己。所有调用点
        （_say_worker / consult worker）都在独立线程里，安全。
        """
        req = SetBool.Request()
        req.data = hold
        future = self._release_client.call_async(req)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if future.done():
                return future.result()
            time.sleep(0.02)
        self.get_logger().warn(f'麦克风服务无响应（{timeout}s）')
        return None

    def _publish_reply(self, text, source, played):
        msg = String()
        msg.data = json.dumps({'text': text, 'source': source, 'audio': played,
                               'ts': time.time()}, ensure_ascii=False)
        self.reply_pub.publish(msg)
        self.get_logger().info(f'reply[{source}]: {text}')


def main(args=None):
    rclpy.init(args=args)
    try:
        node = CloudGatewayNode()
    except SystemExit:
        rclpy.shutdown()
        return
    except Exception as exc:                    # noqa: BLE001
        rclpy.get_logger('cloud_gateway').fatal(f'启动失败：{exc}')
        rclpy.shutdown()
        raise SystemExit(1)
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
