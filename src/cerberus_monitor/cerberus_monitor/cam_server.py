#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""极简 MJPEG 摄像头/视频流服务（给网页面板做视频卡片）。

为什么是 MJPEG
--------------
* 浏览器原生支持 `<img src="...mjpeg">`，不需要 WebRTC/WebSocket 解码，前端零依赖
* 每帧独立 JPEG，丢帧只表现为画面停顿一下，不会像 H.264 那样花屏/卡死
* 3 核板子上 640x480@10fps mjpeg 编码 CPU 基本可以忽略

视频源
------
  --source test          合成测试画面（当前无相机/无硬件时用）
  --source /dev/video0   USB 摄像头（V4L2）
  --source ros:<topic>   暂不支持，见文末说明

用法
----
    python3 TOOLS/web/cam_server.py                    # 测试画面，:8090
    python3 TOOLS/web/cam_server.py --source /dev/video0
    # 浏览器打开 http://<车IP>:8090/

ROS 相机的接法
--------------
真机上用 `ros-humble-web-video-server`（apt 可装）直接出 MJPEG：
    ros2 run web_video_server web_video_server
    http://<车IP>:8080/stream?topic=/camera/color/image_raw&type=mjpeg&quality=60
它的端口默认也是 8080，与面板冲突，用 --port 8091 起面板或多机部署时改一个。
"""

import argparse
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

BOUNDARY = b'--ffmpeg'
FRAME_HEAD = b'--ffmpeg\r\nContent-type: image/jpeg\r\n\r\n'

_latest = b''
_lock = threading.Lock()
_seq = 0


def ffmpeg_cmd(args):
    if args.source == 'test':
        src = ['-re', '-f', 'lavfi', '-i',
               f'testsrc=size={args.size}:rate={args.fps}']
    else:
        src = ['-f', 'v4l2', '-input_format', 'mjpeg', '-i', args.source]
    return ['ffmpeg', '-hide_banner', '-loglevel', 'error', *src,
            '-vf', f'scale={args.size}:force_original_aspect_ratio=decrease',
            '-c:v', 'mjpeg', '-q:v', str(args.quality),
            '-f', 'image2pipe', '-']


def pump(cmd):
    """持续从 ffmpeg 读，按 JPEG 边界切帧，只保留最新一帧。"""
    global _latest, _seq
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, bufsize=0)
    buf = b''
    while True:
        chunk = proc.stdout.read(65536)
        if not chunk:
            print('[cam] ffmpeg 结束，退出码', proc.wait())
            return
        buf += chunk
        while True:
            a = buf.find(b'\xff\xd8')  # JPEG SOI
            b = buf.find(b'\xff\xd9', a + 2) if a >= 0 else -1  # EOI
            if a < 0 or b < 0:
                buf = buf[-1 << 20:] if len(buf) > (1 << 20) else buf
                break
            with _lock:
                _latest = buf[a:b + 2]
                _seq += 1
            buf = buf[b + 2:]


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def do_GET(self):  # noqa: N802
        if self.path.split('?')[0] not in ('/', '/stream.mjpg', '/stream'):
            self.send_error(404)
            return
        if self.path.split('?')[0] == '/':
            body = (b'<html><body style="margin:0;background:#000">'
                    b'<img src="/stream.mjpg" style="width:100%"></body></html>')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        self.send_response(200)
        self.send_header('Content-Type',
                         'multipart/x-mixed-replace; boundary=ffmpeg')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        last = -1
        try:
            while True:
                if _seq != last:
                    with _lock:
                        frame = _latest
                    last = _seq
                    if frame:
                        self.wfile.write(FRAME_HEAD + frame + b'\r\n')
                else:
                    threading.Event().wait(0.05)
        except (BrokenPipeError, ConnectionResetError):
            pass


def ros_pump(topic, quality, size, fps=8):
    """订阅 ROS 图像话题，压缩成 JPEG 放进缓存。

    不用 cv_bridge：板端 cv_bridge 是按 numpy1 编译的，numpy2 下调用
    imgmsg_to_cv2 会报 _ARRAY_API not found 并段错误。这里直接按
    height/step/encoding 解字节，只用 numpy 做数组视图。
    """
    global _latest, _seq
    import cv2
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image

    w_out, h_out = (int(v) for v in size.lower().split('x'))
    jpg_q = max(10, min(95, 100 - quality * 3))  # ffmpeg q:v 7 -> 79
    state = {'encoding': '', 'last': 0.0}
    min_dt = 1.0 / max(1, fps)

    rclpy.init()
    node = Node('mjpeg_bridge')

    def cb(msg):
        global _latest, _seq
        if msg.encoding not in ('rgb8', 'bgr8', 'rgba8', 'bgra8', 'mono8'):
            return
        now = time.monotonic()
        if now - state['last'] < min_dt:   # 限帧：相机 30fps，网页只要几帧
            return
        state['last'] = now
        if msg.encoding != state['encoding']:
            state['encoding'] = msg.encoding
            print(f'[cam] 首帧 encoding={msg.encoding} {msg.width}x{msg.height}'
                  f' step={msg.step} bytes={len(msg.data)}', flush=True)
        h, w = msg.height, msg.width
        n = len(msg.data)
        if not h or not w or n < h * w:
            return
        # 有些驱动 header 里的 encoding/step 与实际 buffer 不符（实测 rgb8 只给了
        # 640*480 字节），所以按真实字节数反推每像素字节数，不盲信 header。
        bpp = n // (h * w)
        if bpp < 1 or bpp > 4:
            return
        row = w * bpp if n == h * w * bpp else msg.step
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        img = buf[:row * h].reshape(h, row)[:, :w * bpp].reshape(h, w, bpp)
        if bpp == 1:
            img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        elif bpp == 3:
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        else:
            img = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
        if img.shape[1] != w_out or img.shape[0] != h_out:
            img = cv2.resize(img, (w_out, h_out))
        ok, out = cv2.imencode('.jpg', img,
                               [int(cv2.IMWRITE_JPEG_QUALITY), jpg_q])
        if ok:
            with _lock:
                _latest = out.tobytes()
                _seq += 1

    node.create_subscription(Image, topic, cb, 1)
    print(f'[cam] ROS 源 {topic} -> {w_out}x{h_out} q={jpg_q} fps={fps}', flush=True)
    rclpy.spin(node)


class Server(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    p = argparse.ArgumentParser(description='MJPEG 视频流服务')
    p.add_argument('--host', default='0.0.0.0')
    p.add_argument('--port', type=int, default=8090)
    p.add_argument('--source', default='test',
                   help='test | /dev/video0 | ros:/camera/color/image_raw')
    p.add_argument('--size', default='640x480')
    p.add_argument('--fps', type=int, default=10)
    p.add_argument('--quality', type=int, default=7, help='越小越清（ffmpeg q:v）')
    a = p.parse_args()

    if a.source.startswith('ros:'):
        topic = a.source[4:]
        threading.Thread(target=ros_pump,
                         args=(topic, a.quality, a.size, a.fps),
                         daemon=True).start()
    else:
        threading.Thread(target=pump, args=(ffmpeg_cmd(a),), daemon=True).start()
    print(f'MJPEG 已启动： http://{a.host}:{a.port}/  (source={a.source})', flush=True)
    Server((a.host, a.port), Handler).serve_forever()


if __name__ == '__main__':
    main()
