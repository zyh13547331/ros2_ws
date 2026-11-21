# 串口收发：字节层 + 协议层
import serial
import threading
import time
import traceback
from typing import Callable, Optional

from cerberus_chassis.x5_protocol import (
    FrameStreamParser, parse_up, build_down,
    LINK_TIMEOUT_MS, UpFrame,
)
from cerberus_chassis.down_seq import DownSeq


class SerialLink:
    """串口收发：接收线程解析上行帧后回调，下行帧由外部按 20ms 周期调用发送。"""

    def __init__(self, port: str, baud: int, seq_file: Optional[str] = None):
        self.ser = serial.Serial(port, baud, timeout=0.05)  # 读超时 50ms
        self.parser = FrameStreamParser("up")  # 上行帧解析器（60 字节、type 0x01）
        self.lock_ = threading.Lock()  # 保护 seq_
        self.running_ = False  # 接收线程运行标志
        self.thread_: Optional[threading.Thread] = None  # 接收线程
        self.callbacks: list[Callable[[UpFrame], None]] = []  # 帧回调，可注册多个
        self.last_rx = 0.0  # 最后一次合法帧的时刻，0 表示从未收到
        # 下行序号必须跨会话续号，否则重启后底盘会有一段不响应，见 down_seq.py
        self.seq_ = DownSeq(seq_file)

    def start(self):
        self.running_ = True
        self.thread_ = threading.Thread(target=self.rx_loop, daemon=True)
        self.thread_.start()

    def stop(self):
        self.running_ = False
        if self.thread_ is not None:
            self.thread_.join(timeout=1.0)
        if self.ser.is_open:
            self.ser.close()
        # 退出前把序号落盘，避免下次启动预留不到位
        self.seq_.save()

    # 注册帧回调
    def on_frame(self, callback: Callable[[UpFrame], None]):
        self.callbacks.append(callback)

    # 发送下行帧
    def send_down(self, vL: int, vR: int, flags: int = 0):
        with self.lock_:
            seq = self.seq_.next()
        frame = build_down(seq=seq, target_left=vL, target_right=vR, flags=flags)

        try:
            self.ser.write(frame)
        except (serial.SerialException, OSError):
            # 串口拔出/写失败不应把上层控制循环带崩
            pass

    # 链路是否存活（按最后一次合法上行帧判定）
    def is_alive(self) -> bool:
        if self.last_rx == 0.0:
            return False
        return (time.monotonic() - self.last_rx) < LINK_TIMEOUT_MS/1000.0

    def rx_loop(self):
        while self.running_:
            try:
                # 只读串口里已经收到的字节。若用 read(256) 阻塞读，115200 下要
                # 攒满 ~4 帧（60 字节/帧）才返回，这 4 帧会在同一毫秒内被处理，
                # 时间戳几乎相同，上层按周期降频时只有第一帧能通过，表现为
                # odom_rate=50 实际只发 ~25Hz。read(1) 保证帧随时间自然铺开。
                pending = self.ser.in_waiting
                chunk = self.ser.read(pending or 1)
            except (serial.SerialException, OSError):
                break
            if not chunk:
                continue
            for raw in self.parser.feed(chunk):
                f = parse_up(raw)
                if f is None:
                    continue
                self.last_rx = time.monotonic()
                # 快照回调列表：回调里增删注册不影响本次遍历
                for callback in list(self.callbacks):
                    try:
                        callback(f)
                    except Exception:
                        # 单个回调抛异常不应杀掉接收线程，否则链路会假死；
                        # 但必须留痕，否则表现为“话题存在却一条数据都没有”，极难定位
                        traceback.print_exc()
                        continue
        self.running_ = False  # 线程退出后同步标志，便于外部判断
