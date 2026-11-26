# MQTT 收发封装：paho-mqtt 2.x / 1.x 双兼容，自带断线重连与订阅恢复
import json
import logging

import paho.mqtt.client as mqtt

# paho-mqtt 2.0 起强制显式声明回调 API 版本；1.x 没有该枚举，做一次能力探测
_CALLBACK_API = getattr(mqtt, 'CallbackAPIVersion', None)


def _reason_ok(reason):
    """把回调里的 reason 判成「成功/失败」。

    paho 2.x 传的是 ReasonCode 对象（没有 __int__，不能 int()），
    paho 1.x 传的是 int rc —— 这里两种都兜住。
    """
    if isinstance(reason, int):
        return reason == 0
    return getattr(reason, 'value', 1) == 0


def _reason_str(reason):
    """把 reason 转成日志可读文本：2.x -> '<code>(<name>)'，1.x -> '<code>'。

    ReasonCode.__str__ 会去查名字表，遇到表里没有的码会抛 KeyError，
    所以这里再包一层，保证「打日志」本身永远不会把网络线程搞崩。
    """
    if isinstance(reason, int):
        return str(reason)
    code = getattr(reason, 'value', '?')
    try:
        name = str(reason)
    except Exception:
        name = 'unknown'
    return f'{code}({name})'


class MqttClient:
    """对 paho-mqtt 的最小封装：只管连接、收发与重连，不掺任何业务逻辑。

    设计要点：
      * 用 connect_async() + loop_start()：broker 暂时不可达时不会抛异常打断节点，
        网络线程会按 reconnect_delay_set() 的间隔自动重连；机器人断网也能照常跑。
      * 订阅登记在 subscribe() 里，真正的 SUBSCRIBE 在 _on_connect() 里发出 ——
        paho 不会替我们记住订阅，这样每次重连都能自动恢复。
      * 回调签名兼容 paho 1.x / 2.x：on_connect/on_disconnect 用 *args 兜住
        2.x 多出来的 properties / disconnect_flags 参数。
    """

    def __init__(self, broker_host, broker_port, client_id='cerberus_pi',
                 keepalive=60, qos=1, username='', password='', logger=None,
                 tls=False, ca_certs='', tls_insecure=False):
        self.broker_host = broker_host
        self.broker_port = int(broker_port)
        self.keepalive = int(keepalive)
        self.qos = int(qos)
        # 传入 rclpy 的 logger 可直接并入 rosout；缺省回退到标准 logging
        self.logger = logger or logging.getLogger('cerberus_monitor.mqtt')
        self._subscriptions = {}   # topic -> qos，重连时按此表恢复订阅
        self._connected = False    # 只在 _on_connect/_on_disconnect 里改
        self._dropping = 0         # 断线期间丢弃的发布计数，仅用于日志去抖
        self._stopping = False     # stop() 期间置位，用来压抑断连日志

        # paho 2.x 必须显式给回调 API 版本；1.x 只接受关键字参数
        if _CALLBACK_API is not None:
            self.client = mqtt.Client(
                _CALLBACK_API.VERSION2, client_id=client_id, clean_session=True)
        else:
            self.client = mqtt.Client(client_id=client_id, clean_session=True)

        if username:
            # password 为空时传 None，避免部分 broker 把空密码当错误凭据
            self.client.username_pw_set(username, password or None)

        # 公网 broker（HiveMQ Cloud / EMQX Cloud 等）强制 TLS，本地 broker 不用。
        # ca_certs 留空 = 用系统 CA 库（Let's Encrypt 签的证书开箱即用），
        # 自签证书才需要填 --cafile 路径。tls_insecure 仅供调试，会关掉主机名校验。
        if tls:
            try:
                self.client.tls_set(ca_certs=(ca_certs or None))
                if tls_insecure:
                    self.client.tls_insecure_set(True)
            except (ValueError, OSError) as exc:
                self.logger.error(f'MQTT TLS setup failed: {exc}')

        # 重连退避：1s 起，指数增长到 30s 封顶，broker 挂了也不会疯狂重试
        self.client.reconnect_delay_set(min_delay=1, max_delay=30)
        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect

    # ---- 连接管理 ----
    def connect(self):
        """非阻塞发起连接；broker 不可达时只记日志，不抛异常打断节点启动。"""
        try:
            self.client.connect_async(self.broker_host, self.broker_port, self.keepalive)
            self.client.loop_start()
        except Exception as exc:   # 端口非法、DNS 解析失败等
            self.logger.error(f'MQTT connect failed: {exc}')

    def is_connected(self):
        """当前是否已连上 broker（以最近一次 CONNACK/DISCONNECT 回调为准）。"""
        return self._connected

    def stop(self):
        """停止网络线程并断开连接；可重复调用。

        先置 _stopping：主动断开也会触发 on_disconnect 回调，此时节点往往
        已经在关停（rosout 已不可用），再打 INFO/WARN 只会刷出误导性的
        “Failed to publish log message to rosout”，所以降为 debug。
        """
        self._stopping = True
        try:
            self.client.loop_stop()
            self.client.disconnect()
        except Exception as exc:
            self.logger.debug(f'MQTT stop ignored: {exc}')

    # 2.x 回调是 (client, userdata, flags, reason_code, properties)，
    # 1.x 是 (client, userdata, flags, rc)，用 *args 同时兜住
    def _on_connect(self, client, userdata, flags, *args):
        reason = args[0] if args else 0
        self._connected = _reason_ok(reason)
        if self._connected:
            self._dropping = 0
            self.logger.info(f'MQTT connected to {self.broker_host}:{self.broker_port}')
            # 重连后必须重新订阅：paho 不保留上一次会话的订阅
            for topic, qos in self._subscriptions.items():
                client.subscribe(topic, qos)
            self.logger.info(
                f'MQTT subscribed: {list(self._subscriptions) or "-"}')
        else:
            self.logger.warning(f'MQTT connect refused, rc={_reason_str(reason)}')

    # 2.x 是 (client, userdata, disconnect_flags, reason_code, properties)，
    # 1.x 是 (client, userdata, rc)，取倒数第二个参数即 reason
    def _on_disconnect(self, client, userdata, *args):
        reason = args[-2] if len(args) >= 2 else (args[0] if args else 0)
        self._connected = False
        # 主动 stop() 时不报 WARN（详见 stop() 的说明）
        log = self.logger.debug if self._stopping else self.logger.warning
        log(f'MQTT disconnected from {self.broker_host}:{self.broker_port}, '
            f'rc={_reason_str(reason)}; auto-reconnect enabled')

    # ---- 收发 ----
    def publish(self, topic, payload_dict):
        """把 dict 序列化成 JSON 发出去。

        断线期间不抛异常：QoS 0 由 paho 直接丢弃，QoS>0 进队列等重连后补发。
        这里只做一次「去抖」提示，避免 0.5Hz 上报把日志刷爆。
        """
        if not self._connected:
            if self._dropping == 0 and not self._stopping:
                self.logger.warning(f'MQTT not connected, dropping uplink to {topic}')
            self._dropping += 1
        self.client.publish(topic, json.dumps(payload_dict, ensure_ascii=False), self.qos)

    def subscribe(self, topic, callback):
        """登记订阅与业务回调；连接建立（或重连）时再真正 SUBSCRIBE。

        callback 收到的是 json.loads 后的对象；解析失败时退化为原始字符串，
        保证不因为一帧坏报文就丢掉整条下行链路。
        """
        def _on_message(client, userdata, msg):
            text = msg.payload.decode('utf-8', errors='replace')
            try:
                data = json.loads(text)
            except Exception:
                data = text
            callback(data)

        self._subscriptions[topic] = self.qos
        self.client.message_callback_add(topic, _on_message)
        if self._connected:
            self.client.subscribe(topic, self.qos)
