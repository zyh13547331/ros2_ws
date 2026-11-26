#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""远程业务逻辑桥：MQTT 命令 -> ROS 服务/动作。

和 monitor_node.py 的分工：
  * monitor_node  只做「搬运」：上行 task_status/odom，下行 command -> TaskCommand。
                  不含任何业务判断，改它容易把遥测链路弄坏。
  * remote_bridge 只做「业务」：解析命令信封、去重、仲裁优先级，然后调用
                  mode_manager / Nav2 / chassis_driver 的真实接口。

为什么要拆成两个节点而不是塞进 monitor_node：
  1. 业务逻辑会频繁改（加命令、调仲裁），遥测链路不该陪着重启；
  2. 业务侧要调 service/action，会阻塞或产生 future，和纯转发的线程模型不同；
  3. 两个节点各自的 MQTT client_id 不同，云端能分别看到它们是否在线。

命令信封（下行，JSON）::

    {
      "msg_id": "uuid",          # 必填，幂等键；缺省时本地生成
      "ts": 1762400000.123,      # 可选，发送方 Unix 时间
      "ttl_ms": 3000,            # 可选，超过即丢弃
      "priority": 2,             # 可选，见 PRIORITY
      "command_type": "nav.goto_indoor",
      "task_id": "t-001",        # 可选，透传到状态/事件
      "payload": { }             # 命令参数；也兼容把参数平铺在顶层
    }

上行主题（与 monitor_node 共用同一前缀）::

    <prefix>/<device_id>/ack         每条命令的受理结果
    <prefix>/<device_id>/event       执行结果、状态迁移、故障
    <prefix>/<device_id>/telemetry   设备健康度，周期上报

设计约束（都是踩过的坑）：
  * MQTT 回调跑在 paho 的网络线程，绝不能在里面 spin 或阻塞等 future，
    否则整条链路卡死。所以回调只入队，rclpy 定时器里再消费。
  * 所有 service/action 调用都用 async + done_callback，从不 result() 等待。
  * 命令先 ack「已受理」，执行结果走 event。ack 表示「我收到了并开始做」，
    不是「已经做完」——4G 延迟下混用这两个语义会让前端状态机变复杂。
  * teleop.cmd 默认不 ack：20Hz 的指令每条回一个 ack 会把流量翻倍。
"""

import json
import math
import os
import queue
import shutil
import socket
import struct
import time
import uuid
from collections import OrderedDict

import rclpy
from action_msgs.msg import GoalStatus
from cerberus_msgs.srv import SetMode
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import FollowWaypoints, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (HistoryPolicy, QoSProfile, ReliabilityPolicy)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .mqtt_client import MqttClient

# 命令优先级：数字越小越优先。
# 急停/解除急停是 0；人工接管是 1；任务与导航是 2；查询与配置是 3。
PRIORITY = {
    'safety.estop': 0,
    'safety.clear_estop': 0,
    'safety.clear_fault': 0,
    'teleop.enable': 1,
    'teleop.disable': 1,
    'teleop.cmd': 1,
    'nav.goto_indoor': 2,
    'nav.waypoints': 2,
    'nav.goto_outdoor': 2,
    'nav.cancel': 2,
    'follow.start': 2,
    'follow.stop': 2,
    'mode.set': 2,
    'task.pause': 2,
    'task.resume': 2,
    'task.cancel': 2,
    'mode.get': 3,
    'task.status': 3,
    'telemetry.get': 3,
    'config.set': 3,
    'localization.relocalize': 2,
    'media.start': 3,
    'media.stop': 3,
    'media.snapshot': 3,
    # 人工播报（网页输入文字 -> 车上 TTS 念出来）。它不改任何运动状态，
    # 只是"替乐乐说话"，所以归到最低优先级，且急停/接管期间也放行。
    'voice.say': 3,
}

# 急停锁存期间仍然放行的命令（否则没法解除急停）
ESTOP_ALLOWED = {
    'safety.estop', 'safety.clear_estop', 'safety.clear_fault',
    'mode.get', 'task.status', 'telemetry.get', 'media.start',
    'media.stop', 'media.snapshot', 'voice.say',
}

# 人工接管期间放行的命令：接管时正是最需要用嘴喊话（"请让一让"）的时候，
# 拦掉 voice.say 会让操作员只能停下机器人才能播报。
TELEOP_ALLOWED = ('teleop.cmd', 'teleop.disable', 'voice.say')

# 人工接管期间拒绝的优先级阈值：>= 2 的地面任务命令一律拒绝
MANUAL_OVERRIDE_MIN_PRIORITY = 2

GOAL_STATUS_NAME = {
    GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
    GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
    GoalStatus.STATUS_EXECUTING: 'EXECUTING',
    GoalStatus.STATUS_CANCELING: 'CANCELING',
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
}

VALID_MODES = ('idle', 'follow', 'waypoint', 'estop', 'teleop')


def _clamp(value, low, high):
    return max(low, min(high, value))


def _as_float(value, default):
    # default 允许为 None：遥测里 batt_v 这类字段在诊断未到达时就是 None，
    # 早期实现直接 float(None) 会让 _publish_telemetry 抛 TypeError，
    # 把整个 bridge 节点带崩（表现为网页遥控完全无响应）。
    try:
        return float(value)
    except (TypeError, ValueError):
        try:
            return float(default)
        except (TypeError, ValueError):
            return None


def _as_int(value, default):
    try:
        return int(value)
    except (TypeError, ValueError):
        try:
            return int(default)
        except (TypeError, ValueError):
            return None


def _quat_from_yaw(yaw):
    """yaw(rad) -> (z, w)。差速车只有 yaw，roll/pitch 恒为 0。"""
    return math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def _cellular_ip():
    """蜂窝接口是否已拿到地址（wwan0 = QMI，ppp0 = PPP）。"""
    for name in ('wwan0', 'ppp0', 'usb0'):
        ip = _read_iface_ip(name)
        if ip:
            return ip
    return None


def _read_default_iface():
    """读 /proc/net/route 找默认路由的网卡名；4G 一般就是 ppp0。"""
    try:
        with open('/proc/net/route', 'r', encoding='utf-8') as handle:
            lines = handle.readlines()[1:]
    except OSError:
        return None
    for line in lines:
        parts = line.split()
        if len(parts) >= 2 and parts[1] == '00000000':
            return parts[0]
    return None


def _read_iface_ip(iface):
    """用 Linux 的 SIOCGIFADDR 取网卡 IPv4；非 Linux/无权限时返回 None。"""
    if not iface:
        return None
    try:
        import fcntl  # 仅 Linux 有
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            packed = struct.pack('256s', iface[:15].encode('utf-8'))
            info = fcntl.ioctl(sock.fileno(), 0x8915, packed)  # SIOCGIFADDR
            return socket.inet_ntoa(info[20:24])
    except Exception:
        return None


def _read_meminfo():
    info = {}
    try:
        with open('/proc/meminfo', 'r', encoding='utf-8') as handle:
            for line in handle:
                key, _, rest = line.partition(':')
                parts = rest.split()
                if parts:
                    info[key] = int(parts[0])   # kB
    except OSError:
        return None, None
    total = info.get('MemTotal')
    avail = info.get('MemAvailable')
    if not total or avail is None:
        return None, None
    return round(total / 1024.0, 1), round(100.0 * (1.0 - avail / total), 1)


def _read_temp_c():
    try:
        with open('/sys/class/thermal/thermal_zone0/temp', 'r',
                  encoding='utf-8') as handle:
            return round(int(handle.read().strip()) / 1000.0, 1)
    except (OSError, ValueError):
        return None


def _read_cpu_times():
    """返回 (总 jiffies, 空闲 jiffies)，用于算两次采样之间的真实占用率。"""
    try:
        with open('/proc/stat', 'r', encoding='utf-8') as handle:
            first = handle.readline()
    except OSError:
        return None
    parts = first.split()
    if not parts or parts[0] != 'cpu':
        return None
    try:
        values = [int(v) for v in parts[1:]]
    except ValueError:
        return None
    if len(values) < 4:
        return None
    idle = values[3] + (values[4] if len(values) > 4 else 0)
    return sum(values), idle


def _read_procs_running():
    try:
        with open('/proc/stat', 'r', encoding='utf-8') as handle:
            for line in handle:
                if line.startswith('procs_running '):
                    return int(line.split()[1])
    except (OSError, ValueError, IndexError):
        pass
    return None


class RemoteBridge(Node):
    """MQTT 命令的业务侧执行器。"""

    def __init__(self):
        super().__init__('remote_bridge')

        # ---- MQTT ----
        self.declare_parameter('broker_host', '100.103.205.8')
        self.declare_parameter('broker_port', 1883)
        self.declare_parameter('keepalive', 60)
        self.declare_parameter('qos', 1)
        self.declare_parameter('username', '')
        self.declare_parameter('password', '')
        # 公网 broker 强制 TLS；本地/内网 broker 保持 false 即可
        self.declare_parameter('mqtt_tls', False)
        self.declare_parameter('mqtt_ca_certs', '')
        self.declare_parameter('mqtt_tls_insecure', False)
        self.declare_parameter('device_id', 'cerberus_01')
        self.declare_parameter('mqtt_client_id', '')
        self.declare_parameter('mqtt_topic_prefix', 'cerberus')
        # 留空则用 <prefix>/<device_id>/command，与 monitor_node 同一个下行入口
        self.declare_parameter('command_topic', '')

        # ---- ROS 接口（改成别的名字即可换实现，不必改代码） ----
        self.declare_parameter('mode_service', '/cerberus/mode/set_mode')
        self.declare_parameter('get_mode_service', '/cerberus/mode/get_mode')
        self.declare_parameter('mode_state_topic', '/cerberus/mode/state')
        # mode_manager 离开移动模式时广播的撤销通知（String，内容为原因）。
        # 本节点持有 Nav2 goal handle，必须自己 cancel。
        self.declare_parameter('cancel_topic', '/cerberus/nav/cancel')
        self.declare_parameter('estop_service', '/chassis/estop')
        self.declare_parameter('clear_fault_service', '/chassis/clear_fault')
        self.declare_parameter('navigate_to_pose_action', '/navigate_to_pose')
        self.declare_parameter('follow_waypoints_action', '/follow_waypoints')
        self.declare_parameter('initial_pose_topic', '/initialpose')
        self.declare_parameter('teleop_topic', 'cmd_vel')
        # 电池电压/底盘状态来自底盘驱动的诊断话题（由 chassis_driver 1Hz 发布）。
        # 拿它一个话题就能拿到 batt_mv/batt_v/batt_pct/state/flags/fault_code 等，
        # 不必再单独订阅 /battery_state 和底盘遥测。
        self.declare_parameter('diagnostics_topic', '/diagnostics')
        # 网页要显示车在哪、雷达看到多近，这两个话题顺手上行
        self.declare_parameter('odom_topic', 'odom')
        self.declare_parameter('scan_topic', '/scan')
        # cerberus_voice 识别出的整句文本（std_msgs/String）。订阅它把语音
        # 转成 event 上行，网页「回执/事件」卡片就能看到「听到：…」。置空=不接。
        self.declare_parameter('voice_text_topic', '/cerberus/voice/text')
        # 语音命中指令（std_msgs/String，内容是 {"text":..,"mode":..} JSON）。
        # 转成 voice_cmd 事件，网页顶部横幅高亮「听到→执行了什么」。置空=不接。
        self.declare_parameter('voice_intent_topic', '/cerberus/voice/intent')
        # 语音状态变迁（std_msgs/String，{"state":"awake|cmd|idle",..}）。
        # 转成 voice_state 事件，网页语音卡片据此显状态灯/唤醒倒计时。置空=不接。
        self.declare_parameter('voice_status_topic', '/cerberus/voice/status')
        # 云端咨询回复（cerberus_cloud 网关发，{"text":..,"source":..}）。
        # 转成 voice_reply 事件，网页语音卡片显对话气泡。置空=不接。
        self.declare_parameter('voice_reply_topic', '/cerberus/voice/reply')
        # 网页人工播报出口：文字发到这个话题，由 cloud_gateway 合成并播报。
        # 置空 = 不支持网页播报（voice.say 命令回 UNKNOWN_COMMAND 会更困惑，
        # 所以留空时仍接受命令但直接回 NOT_READY）。
        self.declare_parameter('voice_say_topic', '/cerberus/voice/say')

        # ---- 行为参数 ----
        # 单点/多点导航要先把仲裁器切到会转发 cmd_vel 的模式，
        # 否则 mode_manager 停在 idle 会一直输出 0 速度。
        # 注：patrol 巡逻模式已移除（导购方向），历史默认值见 Ai 分支。
        self.declare_parameter('indoor_mode', 'waypoint')
        # 室外点：当前没有 GPS/RTK 融合，接口留着但必须明确拒绝
        self.declare_parameter('outdoor_mode', 'waypoint')
        self.declare_parameter('outdoor_enabled', False)
        # 人工接管的限速（最终仍会被 mode_manager 的 max_* 再夹一次）
        self.declare_parameter('teleop_max_v', 0.30)
        self.declare_parameter('teleop_max_w', 0.80)
        # 人工接管时自动切到哪个模式；留空表示不切（由调用方自己保证链路）
        self.declare_parameter('teleop_mode', '')
        # 超过这个时间没有 teleop.cmd 就自动停车并退出接管
        self.declare_parameter('teleop_timeout', 0.5)
        # teleop.cmd 是否回 ack（20Hz 时会显著增加流量，默认关）
        self.declare_parameter('ack_teleop_cmd', False)

        # ---- 节奏与去重 ----
        self.declare_parameter('dispatch_rate', 50.0)
        # 遥测看板要实时，2s 一次；30s 时电量半分钟才动一格，像卡住
        self.declare_parameter('telemetry_interval', 2.0)
        self.declare_parameter('dedup_size', 200)
        self.declare_parameter('queue_size', 100)

        param = self.get_parameter
        self.device_id = str(param('device_id').value)
        prefix = str(param('mqtt_topic_prefix').value)
        if not prefix:
            prefix = 'cerberus'

        # client_id 必须与 monitor_node 不同，否则同 broker 上会互相踢下线
        base_id = str(param('mqtt_client_id').value) or self.device_id
        client_id = (base_id if base_id.endswith('-bridge')
                     else base_id + '-bridge')

        self.topic_command = (str(param('command_topic').value)
                              or f'{prefix}/{self.device_id}/command')
        self.topic_ack = f'{prefix}/{self.device_id}/ack'
        self.topic_event = f'{prefix}/{self.device_id}/event'
        self.topic_telemetry = f'{prefix}/{self.device_id}/telemetry'

        self.teleop_max_v = abs(_as_float(param('teleop_max_v').value, 0.2))
        self.teleop_max_w = abs(_as_float(param('teleop_max_w').value, 0.8))
        self.teleop_timeout = max(
            0.1, _as_float(param('teleop_timeout').value, 0.5))
        self.teleop_mode = str(param('teleop_mode').value).strip().lower()
        self.indoor_mode = str(param('indoor_mode').value).strip().lower()
        self.outdoor_mode = str(param('outdoor_mode').value).strip().lower()
        self.outdoor_enabled = bool(param('outdoor_enabled').value)
        self.ack_teleop_cmd = bool(param('ack_teleop_cmd').value)
        self.telemetry_interval = _as_float(
            param('telemetry_interval').value, 2.0)
        dedup_size = max(10, _as_int(param('dedup_size').value, 200))
        queue_size = max(10, _as_int(param('queue_size').value, 100))

        # ---- 状态 ----
        self._seen = OrderedDict()      # msg_id -> 受理时刻，LRU 去重
        self._dedup_size = dedup_size
        self._queue = queue.Queue(maxsize=queue_size)
        self._mode = ''
        # 用户显式选择的“任务模式”（idle/follow/waypoint/teleop）。急停是叠加态，
        # 不改这个；解除急停/暂停结束后回到它，而不是写死回 idle。
        self._base_mode = 'idle'
        # 用户是否已显式选过任务。false 时用整机上电首次广播的模式 seed
        # base_mode，避免重启后急停解除跳回 idle。
        self._base_mode_user_set = False
        self._mode_state_at = 0.0       # 最近一次收到 /cerberus/mode/state
        self._estop = False
        self._hardware_estop = False
        self._teleop = False
        self._teleop_last = 0.0
        self._paused = False
        self._active_goal = None        # 当前 action goal handle
        self._active_kind = ''
        self._last_goal = None          # (kind, goal_msg)，供 task.resume 重发
        # 最近一帧底盘诊断（key -> 字符串值），telemetry 里再转成数字
        self._diag_values = {}
        self._diag_level = None
        self._diag_message = ''
        # 上一次 /proc/stat 采样：(总 jiffies, 空闲 jiffies)
        self._cpu_prev = _read_cpu_times()

        # ---- MQTT ----
        self.mqtt = MqttClient(
            str(param('broker_host').value),
            param('broker_port').value,
            client_id=client_id,
            keepalive=param('keepalive').value,
            qos=param('qos').value,
            username=str(param('username').value),
            password=str(param('password').value),
            logger=self.get_logger(),
            tls=bool(param('mqtt_tls').value),
            ca_certs=str(param('mqtt_ca_certs').value),
            tls_insecure=bool(param('mqtt_tls_insecure').value))
        self.mqtt.subscribe(self.topic_command, self._on_mqtt_message)
        self.mqtt.connect()

        # ---- ROS 客户端 ----
        self._mode_client = self.create_client(
            SetMode, str(param('mode_service').value))
        self._get_mode_client = self.create_client(
            Trigger, str(param('get_mode_service').value))
        self._estop_client = self.create_client(
            SetBool, str(param('estop_service').value))
        self._clear_fault_client = self.create_client(
            Trigger, str(param('clear_fault_service').value))
        self._nav_client = ActionClient(
            self, NavigateToPose,
            str(param('navigate_to_pose_action').value))
        self._waypoints_client = ActionClient(
            self, FollowWaypoints,
            str(param('follow_waypoints_action').value))

        # ---- ROS 发布/订阅 ----
        self._cmd_pub = self.create_publisher(
            Twist, str(param('teleop_topic').value), 10)
        self._initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, str(param('initial_pose_topic').value), 10)
        self.create_subscription(
            String, str(param('mode_state_topic').value),
            self._on_mode_state, 10)
        self.create_subscription(
            String, str(param('cancel_topic').value),
            self._on_nav_cancel, 10)
        self.create_subscription(
            DiagnosticArray, str(param('diagnostics_topic').value),
            self._on_diagnostics, 10)
        # 语音识别文本 -> event（话题名留空则不订阅，便于没装语音节点时关掉）
        self._voice_topic = str(param('voice_text_topic').value).strip()
        if self._voice_topic:
            self.create_subscription(
                String, self._voice_topic, self._on_voice_text, 10)
        self._voice_intent_topic = str(param('voice_intent_topic').value).strip()
        if self._voice_intent_topic:
            self.create_subscription(
                String, self._voice_intent_topic, self._on_voice_intent, 10)
        self._voice_status_topic = str(param('voice_status_topic').value).strip()
        if self._voice_status_topic:
            self.create_subscription(
                String, self._voice_status_topic, self._on_voice_status, 10)
        self._voice_reply_topic = str(param('voice_reply_topic').value).strip()
        if self._voice_reply_topic:
            self.create_subscription(
                String, self._voice_reply_topic, self._on_voice_reply, 10)

        # 网页人工播报：面板 -> MQTT voice.say -> 这里 -> /cerberus/voice/say
        self._voice_say_topic = str(param('voice_say_topic').value).strip()
        if self._voice_say_topic:
            self._voice_say_pub = self.create_publisher(
                String, self._voice_say_topic, 10)
        else:
            self._voice_say_pub = None

        # ---- 位姿 / 雷达（给网页看真实数据） ----
        self._latest_odom = None
        self._scan_min = None
        self._scan_points = 0
        self._scan_seen = 0.0
        self._scan_count = 0
        self._scan_window = time.time()
        self._scan_hz = 0.0
        self.create_subscription(
            Odometry, str(param('odom_topic').value), self._on_odom, 10)
        # 雷达驱动是 BEST_EFFORT，订阅端不匹配就一帧收不到
        scan_qos = QoSProfile(depth=1,
                              reliability=ReliabilityPolicy.BEST_EFFORT,
                              history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(
            LaserScan, str(param('scan_topic').value), self._on_scan, scan_qos)

        # ---- 定时器 ----
        self.create_timer(1.0 / max(1.0, _as_float(
            param('dispatch_rate').value, 50.0)), self._drain_queue)
        self.create_timer(0.1, self._teleop_watchdog)
        if self.telemetry_interval > 0.0:
            self.create_timer(self.telemetry_interval, self._publish_telemetry)

        self.get_logger().info(
            f'remote_bridge 已启动：cmd={self.topic_command} '
            f'ack={self.topic_ack} event={self.topic_event} '
            f'client_id={client_id}')
        self._publish_telemetry()

    # ================= 下行入口（paho 网络线程） =================

    def _on_mqtt_message(self, data):
        """只做校验与入队：这里跑在 MQTT 网络线程，不能碰 rclpy 的 future。"""
        if not isinstance(data, dict):
            self._ack('', False, 'BAD_ENVELOPE',
                      'payload 不是 JSON 对象')
            return
        msg_id = str(data.get('msg_id') or '')
        if not msg_id:
            msg_id = f'local-{uuid.uuid4().hex[:12]}'
        if msg_id in self._seen:
            self.get_logger().debug(f'重复命令 {msg_id}，已忽略')
            return
        self._remember(msg_id)
        try:
            self._queue.put_nowait(data)
        except queue.Full:
            self._ack(msg_id, False, 'BUSY', '命令队列已满，请稍后重试')

    def _remember(self, msg_id):
        self._seen[msg_id] = time.monotonic()
        while len(self._seen) > self._dedup_size:
            self._seen.popitem(last=False)

    # ================= 消费队列（rclpy 线程） =================

    def _drain_queue(self):
        """每次最多处理 8 条，避免一条慢命令把定时器拖住。"""
        for _ in range(8):
            try:
                cmd = self._queue.get_nowait()
            except queue.Empty:
                return
            try:
                self._dispatch(cmd)
            except Exception as exc:      # 业务代码出错不能拖垮节点
                self.get_logger().error(f'处理命令失败：{exc}')
                self._ack(str(cmd.get('msg_id') or ''), False, 'INTERNAL',
                          f'内部错误：{exc}')

    def _dispatch(self, cmd):
        ctype = str(cmd.get('command_type') or '').strip()
        msg_id = str(cmd.get('msg_id') or '')
        task_id = str(cmd.get('task_id') or '')

        if not ctype:
            self._ack(msg_id, False, 'BAD_ENVELOPE', '缺少 command_type')
            return

        if self._expired(cmd):
            self._ack(msg_id, False, 'EXPIRED', '命令已超过 ttl_ms')
            return

        priority = _as_int(cmd.get('priority'), PRIORITY.get(ctype, 2))

        if (self._estop or self._hardware_estop) \
            and ctype not in ESTOP_ALLOWED:
            self._ack(msg_id, False, 'ESTOP_LATCHED',
                      '急停已锁存，先发 safety.clear_estop')
            return

        if (self._teleop and priority >= MANUAL_OVERRIDE_MIN_PRIORITY
                and ctype not in TELEOP_ALLOWED):
            self._ack(msg_id, False, 'MANUAL_OVERRIDE',
                      '人工接管中，先发 teleop.disable')
            return

        handler = getattr(self, '_cmd_' + ctype.replace('.', '_'), None)
        if handler is None:
            self._ack(msg_id, False, 'UNKNOWN_COMMAND',
                      f'不支持的命令 {ctype}')
            return

        payload = cmd.get('payload') or {}
        if isinstance(payload, str):
            try:
                payload = json.loads(payload)
            except Exception:
                payload = {}
        if not isinstance(payload, dict):
            payload = {}

        handler(cmd, payload, msg_id, task_id)

    @staticmethod
    def _expired(cmd):
        """ttl 校验。

        放宽到 max(ttl, 2s) 的原因：车端与云端时钟不一定同步，严格按 ttl
        会把「时钟差 1s」误判成过期。宁可多执行一条旧命令，也不能因为
        时钟漂移让整条下行链路失效。
        """
        ts = cmd.get('ts')
        ttl_ms = cmd.get('ttl_ms')
        if ts is None or ttl_ms is None:
            return False
        try:
            age = time.time() - float(ts)
            limit = max(float(ttl_ms) / 1000.0, 2.0)
        except (TypeError, ValueError):
            return False
        # 负 age（时钟快于云端）不当作过期
        return limit > 0.0 and age > limit

    # ================= 工具 =================

    def _ack(self, msg_id, ok, code, message, **extra):
        payload = {
            'device_id': self.device_id,
            'msg_id': msg_id,
            'ok': bool(ok),
            'code': code,
            'message': message,
            'ts': time.time(),
        }
        payload.update(extra)
        self.mqtt.publish(self.topic_ack, payload)

    def _event(self, kind, message, **fields):
        payload = {
            'device_id': self.device_id,
            'ts': time.time(),
            'kind': kind,
            'message': message,
        }
        payload.update(fields)
        self.mqtt.publish(self.topic_event, payload)
        self.get_logger().info(f'event {kind}: {message}')

    @staticmethod
    def _get(payload, cmd, key, default=None):
        """先查 payload，再查顶层。兼容老格式（参数平铺在命令里）。"""
        if key in payload:
            return payload[key]
        if key in cmd:
            return cmd[key]
        return default

    # ================= 模式 / 任务 =================

    def _cmd_mode_set(self, cmd, payload, msg_id, task_id):
        mode = str(self._get(payload, cmd, 'mode', '')).strip().lower()
        if mode not in VALID_MODES:
            self._ack(msg_id, False, 'BAD_ARGUMENT',
                      f'未知模式 {mode!r}，可选 {" / ".join(VALID_MODES)}')
            return
        if not self._activate_mode(mode):
            self._ack(msg_id, False, 'NOT_READY',
                      'mode_manager 未运行（use_task=false？）',
                      task_id=task_id)
            return
        # 用户显式选任务（含显式选 idle）→ 更新基准模式。estop 是叠加态，
        # 不能作为“解除急停后回到的任务”，所以 estop 不更新 base。
        if mode != 'estop':
            self._base_mode = mode
            self._base_mode_user_set = True
        self._ack(msg_id, True, 'ACCEPTED', f'已请求切到 {mode}',
                  task_id=task_id)

    def _cmd_mode_get(self, cmd, payload, msg_id, task_id):
        if not self._get_mode_client.service_is_ready():
            self._ack(msg_id, False, 'NOT_READY',
                      'mode_manager 未运行（use_task=false？）',
                      mode=self._mode)
            return
        future = self._get_mode_client.call_async(Trigger.Request())

        def _done(fut):
            try:
                resp = fut.result()
            except Exception as exc:
                self._event('mode_get_error', str(exc))
                return
            self._event('mode_state', resp.message,
                        success=bool(resp.success))
        future.add_done_callback(_done)
        self._ack(msg_id, True, 'ACCEPTED', '已查询当前模式',
                  mode=self._mode, task_id=task_id)

    def _cmd_follow_start(self, cmd, payload, msg_id, task_id):
        # 跟随的类别白名单由 mode_manager 的 classes_follow 决定，这里只切模式
        note = ''
        target_class = self._get(payload, cmd, 'target_class')
        if target_class:
            note = f'；target_class={target_class} 需在 mode_manager 配 classes_follow'
        if not self._activate_mode('follow'):
            self._ack(msg_id, False, 'NOT_READY',
                      'mode_manager 未运行，无法切到跟随模式',
                      task_id=task_id)
            return
        self._base_mode = 'follow'
        self._base_mode_user_set = True
        self._ack(msg_id, True, 'ACCEPTED', '已切到跟随模式' + note,
                  task_id=task_id)

    def _cmd_follow_stop(self, cmd, payload, msg_id, task_id):
        # 显式停跟随 = 用户要回空闲，基准模式同步改成 idle。
        self._base_mode = 'idle'
        self._activate_mode('idle')
        self._ack(msg_id, True, 'ACCEPTED', '已退出跟随', task_id=task_id)

    # ================= 导航 =================

    def _cmd_nav_goto_indoor(self, cmd, payload, msg_id, task_id):
        try:
            x = float(self._get(payload, cmd, 'x'))
            y = float(self._get(payload, cmd, 'y'))
        except (TypeError, ValueError):
            self._ack(msg_id, False, 'BAD_ARGUMENT', '缺少数值型 x/y')
            return

        yaw = self._get(payload, cmd, 'yaw')
        yaw_deg = self._get(payload, cmd, 'yaw_deg')
        if yaw is None and yaw_deg is not None:
            yaw = math.radians(_as_float(yaw_deg, 0.0))
        yaw = _as_float(0.0 if yaw is None else yaw, 0.0)
        frame_id = str(self._get(payload, cmd, 'frame_id', 'map'))

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        z, w = _quat_from_yaw(yaw)
        goal.pose.pose.orientation.z = z
        goal.pose.pose.orientation.w = w

        self._base_mode = self.indoor_mode
        self._activate_mode(self.indoor_mode)
        self._send_goal('nav', goal, msg_id, task_id,
                        f'室内点 ({x:.2f}, {y:.2f}, yaw={math.degrees(yaw):.1f}°)')

    def _cmd_nav_waypoints(self, cmd, payload, msg_id, task_id):
        points = self._get(payload, cmd, 'points')
        if not isinstance(points, list) or not points:
            self._ack(msg_id, False, 'BAD_ARGUMENT',
                      'points 必须是非空数组')
            return

        goal = FollowWaypoints.Goal()
        for index, point in enumerate(points):
            if not isinstance(point, dict):
                self._ack(msg_id, False, 'BAD_ARGUMENT',
                          f'points[{index}] 不是对象')
                return
            try:
                px = float(point.get('x'))
                py = float(point.get('y'))
            except (TypeError, ValueError):
                self._ack(msg_id, False, 'BAD_ARGUMENT',
                          f'points[{index}] 缺少数值型 x/y')
                return
            pyaw = point.get('yaw')
            if pyaw is None and point.get('yaw_deg') is not None:
                pyaw = math.radians(_as_float(point.get('yaw_deg'), 0.0))
            pyaw = _as_float(0.0 if pyaw is None else pyaw, 0.0)

            stamped = PoseStamped()
            stamped.header.frame_id = str(point.get('frame_id', 'map'))
            stamped.header.stamp = self.get_clock().now().to_msg()
            stamped.pose.position.x = px
            stamped.pose.position.y = py
            qz, qw = _quat_from_yaw(pyaw)
            stamped.pose.orientation.z = qz
            stamped.pose.orientation.w = qw
            goal.poses.append(stamped)

        loops = _as_int(self._get(payload, cmd, 'loops', 0), 0)
        if loops > 0 and hasattr(goal, 'number_of_loops'):
            goal.number_of_loops = loops
        if hasattr(goal, 'stop_on_failure'):
            # 与 nav2_params.yaml 里的 false 相反：远程任务少一个点必须让人知道，
            # 不能静默跳过继续跑
            goal.stop_on_failure = True

        note = ''
        pause_ms = self._get(payload, cmd, 'pause_ms')
        if pause_ms is not None:
            note = '；pause_ms 由 Nav2 的 wait_at_waypoint 统一控制，逐点无效'

        self._base_mode = self.indoor_mode
        self._activate_mode(self.indoor_mode)
        self._send_goal('wps', goal, msg_id, task_id,
                        f'{len(goal.poses)} 个航点' + note)

    def _cmd_nav_goto_outdoor(self, cmd, payload, msg_id, task_id):
        # 诚实拒绝：工程里没有 GPS/RTK 融合与经纬度导航（见 CONTROL_COMMANDS.md）
        reason = ('室外点未实现：无 GPS/RTK 融合与经纬度导航，'
                  '仅保留接口') if self.outdoor_enabled else \
                 ('室外点默认关闭（outdoor_enabled=false），'
                  '且当前无 GPS/RTK 融合实现')
        self._ack(msg_id, False, 'UNSUPPORTED', reason,
                  mode=self.outdoor_mode, task_id=task_id)

    def _cmd_nav_cancel(self, cmd, payload, msg_id, task_id):
        cancelled = self._cancel_active_goal()
        self._paused = False
        self._base_mode = 'idle'
        self._activate_mode('idle')
        self._ack(msg_id, True, 'ACCEPTED',
                  '已取消导航' if cancelled else '当前没有活动导航',
                  task_id=task_id)

    def _cmd_task_cancel(self, cmd, payload, msg_id, task_id):
        cancelled = self._cancel_active_goal()
        self._paused = False
        self._last_goal = None
        self._base_mode = 'idle'
        self._activate_mode('idle')
        self._ack(msg_id, True, 'ACCEPTED',
                  f'任务已取消（活动目标：{"是" if cancelled else "否"}）',
                  task_id=task_id)

    def _cmd_task_pause(self, cmd, payload, msg_id, task_id):
        if self._last_goal is None:
            self._ack(msg_id, False, 'NO_TASK', '没有可暂停的任务')
            return
        cancelled = self._cancel_active_goal()
        self._paused = True
        self._activate_mode('idle')
        self._ack(msg_id, True, 'ACCEPTED',
                  '任务已暂停' if cancelled else '任务已标记暂停',
                  task_id=task_id)

    def _cmd_task_resume(self, cmd, payload, msg_id, task_id):
        if not self._paused or self._last_goal is None:
            self._ack(msg_id, False, 'NO_TASK', '没有可恢复的任务')
            return
        kind, goal = self._last_goal
        self._paused = False
        self._base_mode = self.indoor_mode
        self._activate_mode(self.indoor_mode)
        self._send_goal(kind, goal, msg_id, task_id, '恢复任务')
        # 注意：resume 是「重新下发上次目标」，不是从断点续跑；
        # Nav2 的 FollowWaypoints 没有断点续跑语义，只能整串重发。

    def _cmd_task_status(self, cmd, payload, msg_id, task_id):
        self._ack(msg_id, True, 'OK', '当前状态', state={
            'mode': self._mode,
            'estop': self._estop,
            'teleop': self._teleop,
            'paused': self._paused,
            'active_goal': self._active_kind or None,
            'mqtt_connected': self.mqtt.is_connected(),
        }, task_id=task_id)

    def _cmd_telemetry_get(self, cmd, payload, msg_id, task_id):
        self._publish_telemetry()
        self._ack(msg_id, True, 'OK', '遥测已发布到 telemetry 主题',
                  task_id=task_id)

    # ================= 人工控制 =================

    def _cmd_teleop_enable(self, cmd, payload, msg_id, task_id):
        self._teleop = True
        self._teleop_last = time.monotonic()
        # 人工接管是“瞬时叠加”：不改 _base_mode。松开/异常后 _stop_teleop
        # 会回到用户进入接管前的任务（base_mode），而不是写死 idle。

        max_v = abs(_as_float(
            self._get(payload, cmd, 'max_v', self.teleop_max_v),
            self.teleop_max_v))
        max_w = abs(_as_float(
            self._get(payload, cmd, 'max_w', self.teleop_max_w),
            self.teleop_max_w))
        # 只允许收紧，不允许通过远程把上限放大到超过本节点配置
        self.teleop_max_v = min(max_v, abs(_as_float(
            self.get_parameter('teleop_max_v').value, 0.2)))
        self.teleop_max_w = min(max_w, abs(_as_float(
            self.get_parameter('teleop_max_w').value, 0.8)))

        notes = []
        if self.teleop_mode:
            if self._activate_mode(self.teleop_mode):
                notes.append(f'已请求模式 {self.teleop_mode}')
            else:
                notes.append('mode_manager 未运行，teleop_mode 未生效')
        elif self._mode_manager_alive():
            # 仲裁器在 idle 时会 20Hz 输出 0，人工控制会被它盖掉
            notes.append('注意：mode_manager 在线，需把它切到会转发 '
                         f'{self.get_parameter("teleop_topic").value} 的模式')
        self._ack(msg_id, True, 'ACCEPTED', '人工接管已开启', notes=notes,
                  max_v=self.teleop_max_v, max_w=self.teleop_max_w,
                  task_id=task_id)
        self._event('teleop_started', '人工接管开始',
                    max_v=self.teleop_max_v, max_w=self.teleop_max_w)

    def _cmd_teleop_cmd(self, cmd, payload, msg_id, task_id):
        if not self._teleop:
            self._ack(msg_id, False, 'NEED_ENABLE', '请先发送 teleop.enable')
            return
        vx = _clamp(_as_float(self._get(payload, cmd, 'vx', 0.0), 0.0),
                    -self.teleop_max_v, self.teleop_max_v)
        wz = _clamp(_as_float(self._get(payload, cmd, 'wz', 0.0), 0.0),
                    -self.teleop_max_w, self.teleop_max_w)
        twist = Twist()
        twist.linear.x = vx
        twist.angular.z = wz
        self._cmd_pub.publish(twist)
        self._teleop_last = time.monotonic()
        if self.ack_teleop_cmd:
            self._ack(msg_id, True, 'OK', f'vx={vx:.2f} wz={wz:.2f}')

    def _cmd_teleop_disable(self, cmd, payload, msg_id, task_id):
        self._stop_teleop('收到 teleop.disable')
        self._ack(msg_id, True, 'ACCEPTED', '人工接管已结束', task_id=task_id)

    def _stop_teleop(self, reason):
        if not self._teleop:
            return
        self._teleop = False
        self._cmd_pub.publish(Twist())     # 立刻发一帧 0，不等看门狗
        # 结束人工接管：回到进入接管前的任务模式（base_mode），而不是写死 idle。
        self._activate_mode(self._base_mode)
        self._event('teleop_stopped', reason)

    def _teleop_watchdog(self):
        """人工控制断线兜底：4G 掉线时不能指望调用方再发一帧 0。"""
        if not self._teleop:
            return
        if time.monotonic() - self._teleop_last > self.teleop_timeout:
            self._stop_teleop(
                f'{self.teleop_timeout:.1f}s 未收到 teleop.cmd，自动停车')

    # ================= 安全 =================

    def _cmd_safety_estop(self, cmd, payload, msg_id, task_id):
        # 先确认服务真的调得到，再改本地状态：否则底盘没收到急停，
        # 云端却以为已锁存，后续所有任务都会被 MANUAL/ESTOP 规则莫名其妙地拒掉
        if not self._call_setbool(self._estop_client, True,
                                  'chassis/estop(true)'):
            self._ack(msg_id, False, 'NOT_READY',
                      'chassis/estop 服务不可用，未下发急停')
            return
        self._estop = True
        self._teleop = False
        self._paused = False
        self._cmd_pub.publish(Twist())
        self._cancel_active_goal()
        self._activate_mode('estop')
        self._ack(msg_id, True, 'ACCEPTED', '急停已下发', task_id=task_id)
        self._event('estop', '远程急停', task_id=task_id)

    def _cmd_safety_clear_estop(self, cmd, payload, msg_id, task_id):
        if not self._call_setbool(self._estop_client, False,
                                  'chassis/estop(false)'):
            self._ack(msg_id, False, 'NOT_READY',
                      'chassis/estop 服务不可用，未解除急停')
            return
        self._estop = False
        # 急停是叠加态，解除后回到急停前的任务模式，不要甩回空闲。
        self._activate_mode(self._base_mode)
        self._ack(msg_id, True, 'ACCEPTED',
                  f'急停解除已下发（回到 {self._base_mode}）', task_id=task_id)

    def _cmd_safety_clear_fault(self, cmd, payload, msg_id, task_id):
        if not self._call_trigger(self._clear_fault_client,
                                  'chassis/clear_fault'):
            self._ack(msg_id, False, 'NOT_READY',
                      'chassis/clear_fault 服务不可用')
            return
        self._ack(msg_id, True, 'ACCEPTED', '清故障已下发', task_id=task_id)

    # ================= 视频（RTC，仅留接口） =================

    def _cmd_media_start(self, cmd, payload, msg_id, task_id):
        self._ack(msg_id, False, 'UNSUPPORTED',
                  '视频走 WebRTC，信令与推流在媒体服务侧，'
                  '本节点不承载视频通道',
                  task_id=task_id)

    def _cmd_media_stop(self, cmd, payload, msg_id, task_id):
        self._ack(msg_id, False, 'UNSUPPORTED',
                  '视频走 WebRTC，请向媒体服务发送停止指令',
                  task_id=task_id)

    def _cmd_media_snapshot(self, cmd, payload, msg_id, task_id):
        self._ack(msg_id, False, 'UNSUPPORTED',
                  '抓拍未实现；当前可从 /camera 图像话题本地取帧',
                  task_id=task_id)

    # ================= 配置 / 定位 =================

    def _cmd_config_set(self, cmd, payload, msg_id, task_id):
        """只放开本节点自己的可热改参数。

        不代理 mode_manager / Nav2 的参数：它们大多在初始化时读进成员变量，
        改了不生效，远程改完反而让人以为限速已经变了。
        """
        applied = {}
        for key in ('teleop_max_v', 'teleop_max_w'):
            if key in payload:
                value = abs(_as_float(payload[key], getattr(self, key)))
                setattr(self, key, value)
                applied[key] = value
        if not applied:
            self._ack(msg_id, False, 'UNSUPPORTED',
                      '可配置项仅 teleop_max_v / teleop_max_w',
                      task_id=task_id)
            return
        self._ack(msg_id, True, 'OK', '配置已生效', applied=applied,
                  task_id=task_id)

    def _cmd_localization_relocalize(self, cmd, payload, msg_id, task_id):
        try:
            x = float(self._get(payload, cmd, 'x'))
            y = float(self._get(payload, cmd, 'y'))
        except (TypeError, ValueError):
            self._ack(msg_id, False, 'BAD_ARGUMENT', '缺少数值型 x/y')
            return
        yaw = self._get(payload, cmd, 'yaw')
        if yaw is None and self._get(payload, cmd, 'yaw_deg') is not None:
            yaw = math.radians(_as_float(
                self._get(payload, cmd, 'yaw_deg'), 0.0))
        yaw = _as_float(0.0 if yaw is None else yaw, 0.0)

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = str(self._get(payload, cmd, 'frame_id', 'map'))
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        qz, qw = _quat_from_yaw(yaw)
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        # 0 协方差会被 AMCL 当成「完全确定」，给一个保守的对角值
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685
        self._initial_pose_pub.publish(msg)
        self._ack(msg_id, True, 'OK', '已下发初始位姿',
                  x=x, y=y, yaw_deg=math.degrees(yaw), task_id=task_id)

    # ================= ROS 调用封装 =================

    def _on_mode_state(self, msg):
        self._mode = str(msg.data).strip().lower()
        self._mode_state_at = time.monotonic()
        # 上电首次同步：用户还没显式选过任务时，把整机初始模式当作基准并一次性
        # 锁定（置 user_set），之后被动广播不再覆盖——否则配了非空 teleop_mode 时，
        # 一次 teleop 广播就会把基准污染成 'teleop' 卡住。
        if not self._base_mode_user_set and self._mode not in ('', 'estop'):
            self._base_mode = self._mode
            self._base_mode_user_set = True

    def _on_voice_text(self, msg):
        """语音识别整句 -> event 上行，让网页「回执/事件」卡片显示「听到：…」。

        只转发不动作：语音切模式由 cerberus_voice 自己调 mode_service 完成，
        这里纯粹是把文本搬上 MQTT 给前端看，避免同一句话触发两次。
        """
        text = str(msg.data).strip()
        if text:
            self._event('voice', text)

    def _on_voice_intent(self, msg):
        """语音命中指令 -> voice_cmd 事件（带 mode），供网页顶部横幅高亮。

        intent 话题内容是 {"text":..,"mode":..} 的 JSON。解析失败就退化成
        把原文当 message，不让一条坏消息打断上行。
        """
        raw = str(msg.data)
        try:
            data = json.loads(raw)
            text = str(data.get('text', '')).strip()
            mode = str(data.get('mode', '')).strip()
        except (ValueError, AttributeError):
            text, mode = raw.strip(), ''
        if text or mode:
            self._event('voice_cmd', text or mode, mode=mode)

    def _on_voice_status(self, msg):
        """语音状态变迁 -> voice_state 事件，供网页语音卡片显状态灯/倒计时。

        status 话题内容 {"state":"awake|cmd|idle","text":..,"mode":..,"window":..}。
        解析失败退化成把原文当 state，不让坏消息打断上行。
        """
        raw = str(msg.data)
        try:
            data = json.loads(raw)
            state = str(data.get('state', '')).strip()
            text = str(data.get('text', '')).strip()
            mode = str(data.get('mode', '')).strip()
            window = float(data.get('window', 0.0) or 0.0)
        except (ValueError, AttributeError):
            state, text, mode, window = raw.strip(), '', '', 0.0
        if state:
            self._event('voice_state', text or state, state=state,
                        mode=mode, window=window)

    def _on_voice_reply(self, msg):
        """云端/兜底回复 -> voice_reply 事件，网页语音卡片显对话气泡。

        内容是 {"text":..,"source":"cloud|offline","audio":bool}。解析失败
        退化为把原文当回复文本。
        """
        raw = str(msg.data)
        try:
            data = json.loads(raw)
            text = str(data.get('text', '')).strip()
            source = str(data.get('source', 'cloud')).strip()
            audio = bool(data.get('audio', False))
        except (ValueError, AttributeError):
            text, source, audio = raw.strip(), 'cloud', False
        if text:
            self._event('voice_reply', text, source=source, audio=audio)

    # ================= 网页人工播报 =================

    def _cmd_voice_say(self, cmd, payload, msg_id, task_id):
        """网页输入一段文字 -> 车上念出来。

        只转发、不自己合成：TTS 引擎和放音设备都在 cloud_gateway 那边
        （它有 edge-tts + ffmpeg + 正确的 plughw 设备和对声卡的使用顺序），
        这里再实现一遍只会多一份竞态。语音节点/网关没起时直接回 NOT_READY，
        比让操作员盯着网页等一个永远不会响的喇叭强。
        """
        text = str(self._get(payload, cmd, 'text', '')).strip()
        if not text:
            self._ack(msg_id, False, 'BAD_ARGUMENT', 'text 不能为空')
            return
        if len(text) > 200:
            # 200 字 ≈ 40 秒语音。再长大概率是误粘贴，且 TTS 请求会超时。
            self._ack(msg_id, False, 'BAD_ARGUMENT',
                      f'text 太长（{len(text)} 字），上限 200 字')
            return
        if self._voice_say_pub is None:
            self._ack(msg_id, False, 'NOT_READY',
                      'voice_say_topic 未配置，网页播报不可用')
            return
        msg = String()
        msg.data = text
        self._voice_say_pub.publish(msg)
        self._ack(msg_id, True, 'OK', '已发送到车上播报', text=text)
        # 网页不知道 TTS 是否成功（异步），先记一条事件让操作员看到自己的话
        self._event('voice_say', text, source='web')

    def _on_diagnostics(self, msg):
        """缓存底盘诊断（chassis_driver 1Hz 发布）。

        只做「摊平成 key -> 字符串」，类型转换放到 _publish_telemetry 里做：
        这里跑在 ROS 回调线程，越简单越不容易卡住 1Hz 的诊断流。

        必须只认 name 含 chassis 的那一段：/diagnostics 上有多路发布者
        （chassis_driver、Nav2 的 lifecycle_manager、robot_localization 的 ekf），
        各按自己节奏发**整帧**。旧实现把"最后到达的那一帧"整体覆盖进缓存，
        于是 Nav2/ekf 帧一到就把 chassis 的 batt_* 键冲没，网页电压/电量随机
        变空（实测 power=None 即此）。其余发布者的键与电池/底盘无关，忽略。
        """
        if not msg.status:
            return
        chassis = None
        for st in msg.status:
            if 'chassis' in st.name:
                chassis = st
                break
        if chassis is None:
            return
        self._diag_values = {kv.key: kv.value for kv in chassis.values}
        state = str(self._diag_values.get('state', '')).strip().upper()
        flags = {flag.strip().upper() for flag in
                 str(self._diag_values.get('flags', '')).split(',')}
        self._hardware_estop = (
            state == 'ESTOP' or 'ESTOP' in flags
            or 'ESTOP' in str(chassis.message).upper())
        # DiagnosticStatus.level 在 rclpy 里是 byte（uint8），不是 int：
        # 直接 int(level) 会抛 ValueError: invalid literal ... b'\x00'
        level = chassis.level
        if isinstance(level, (bytes, bytearray)):
            level = level[0] if len(level) else 0
        self._diag_level = int(level)
        self._diag_message = str(chassis.message)

    def _mode_manager_alive(self):
        return (self._mode_state_at > 0.0
                and time.monotonic() - self._mode_state_at < 3.0)

    def _activate_mode(self, mode):
        """请求切模式。返回 False 表示服务不可用（没启用任务层）。"""
        if not mode:
            return False
        if not self._mode_client.service_is_ready():
            self.get_logger().debug(
                f'{self.get_parameter("mode_service").value} 不可用，'
                f'跳过切模式 {mode}')
            return False
        request = SetMode.Request()
        request.mode = mode
        # 这两个字段当前不被 mode_manager 使用（它按模式决定视觉开关），
        # 仍显式赋值，避免以后改成读取时行为不确定
        request.vision_enabled = False
        request.enable_classes = []
        future = self._mode_client.call_async(request)

        def _done(fut):
            try:
                resp = fut.result()
            except Exception as exc:
                self._event('mode_error', str(exc), mode=mode)
                return
            self._mode = mode if resp.success else self._mode
            self._event('mode_result', resp.message,
                        mode=mode, success=bool(resp.success))
        future.add_done_callback(_done)
        return True

    def _send_goal(self, kind, goal, msg_id, task_id, summary):
        client = self._nav_client if kind == 'nav' else self._waypoints_client
        if not client.server_is_ready():
            name = ('/navigate_to_pose' if kind == 'nav'
                    else '/follow_waypoints')
            self._ack(msg_id, False, 'NOT_READY',
                      f'{name} action 未就绪（Nav2 未启动？）')
            return

        self._last_goal = (kind, goal)
        self._paused = False
        future = client.send_goal_async(goal)
        future.add_done_callback(
            lambda fut: self._on_goal_response(fut, kind, task_id))
        self._ack(msg_id, True, 'ACCEPTED', f'已提交：{summary}',
                  task_id=task_id)

    def _on_goal_response(self, future, kind, task_id):
        try:
            goal_handle = future.result()
        except Exception as exc:
            self._event('goal_error', str(exc), goal_kind=kind)
            return
        if not goal_handle.accepted:
            self._event('goal_rejected', 'Nav2 拒绝了目标', goal_kind=kind)
            return
        self._active_goal = goal_handle
        self._active_kind = kind
        # 字段名必须是 goal_kind：_event 的第一个形参就叫 kind（事件类型），
        # 写成 kind=kind 会 TypeError 把整个 bridge 打挂。
        self._event('goal_started', '导航开始', goal_kind=kind,
                    task_id=task_id)
        goal_handle.get_result_async().add_done_callback(
            lambda fut: self._on_goal_result(fut, kind))

    def _on_goal_result(self, future, kind):
        try:
            status = future.result().status
        except Exception as exc:
            self._event('goal_error', str(exc), goal_kind=kind)
            self._active_goal = None
            self._active_kind = ''
            return
        name = GOAL_STATUS_NAME.get(status, str(status))
        self._active_goal = None
        self._active_kind = ''
        self._event('goal_finished', f'导航结束：{name}',
                    goal_kind=kind, status=name)

    def _on_nav_cancel(self, message):
        """模式管理器广播撤销时，撤销本节点持有的导航目标。"""
        if self._active_goal is None:
            return
        reason = str(message.data).strip() or '未说明原因'
        self.get_logger().info(f'收到导航撤销通知（{reason}），取消当前目标')
        self._cancel_active_goal()

    def _cancel_active_goal(self):
        handle = self._active_goal
        if handle is None:
            return False
        try:
            handle.cancel_goal_async()
        except Exception as exc:
            self.get_logger().warn(f'取消目标失败：{exc}')
        self._active_goal = None
        self._active_kind = ''
        return True

    def _call_setbool(self, client, value, name):
        """返回 False 表示服务没起，调用方负责回 ack 并保持本地状态不变。"""
        if not client.service_is_ready():
            return False
        request = SetBool.Request()
        request.data = bool(value)
        self._call_service(client, request, name)
        return True

    def _call_trigger(self, client, name):
        if not client.service_is_ready():
            return False
        self._call_service(client, Trigger.Request(), name)
        return True

    def _call_service(self, client, request, name):
        future = client.call_async(request)

        def _done(fut):
            try:
                resp = fut.result()
            except Exception as exc:
                self._event('service_error', f'{name}: {exc}')
                return
            ok = bool(getattr(resp, 'success', True))
            message = str(getattr(resp, 'message', '')) or (
                '完成' if ok else '失败')
            self._event('service_result', message,
                        service=name, success=ok)
        future.add_done_callback(_done)

    # ================= 遥测 =================

    # ---- 位姿 / 雷达 ----
    def _on_odom(self, msg):
        """只缓存最新一帧，上报节奏跟 telemetry_interval 走。"""
        self._latest_odom = msg

    def _on_scan(self, msg):
        vals = [r for r in msg.ranges
                if msg.range_min < r < msg.range_max and r == r]
        self._scan_min = min(vals) if vals else None
        self._scan_points = len(vals)
        self._scan_seen = time.time()
        self._scan_count += 1

    def _pose_payload(self):
        if self._latest_odom is None:
            return None
        pose = self._latest_odom.pose.pose
        tw = self._latest_odom.twist.twist
        return {
            'x': round(pose.position.x, 2),
            'y': round(pose.position.y, 2),
            'yaw': round(math.degrees(
                2.0 * math.atan2(pose.orientation.z, pose.orientation.w)), 1),
            'vx': round(tw.linear.x, 2),
            'wz': round(tw.angular.z, 2),
        }

    def _sensors_payload(self):
        now = time.time()
        if now - self._scan_window >= 2.0:
            self._scan_hz = round(self._scan_count / (now - self._scan_window), 1)
            self._scan_count = 0
            self._scan_window = now
        return {
            'scan_hz': self._scan_hz,
            'scan_min_m': None if self._scan_min is None else round(self._scan_min, 2),
            'scan_points': self._scan_points,
            'scan_age_s': (round(now - self._scan_seen, 1)
                           if self._scan_seen else None),
        }

    def _publish_telemetry(self):
        iface = _read_default_iface()
        mem_total, mem_used_pct = _read_meminfo()
        try:
            disk = shutil.disk_usage('/')
            disk_pct = round(100.0 * (1.0 - disk.free / disk.total), 1)
        except OSError:
            disk_pct = None
        try:
            load1 = os.getloadavg()[0]
        except (OSError, AttributeError):
            load1 = None

        # 真实 CPU 占用率：load1 是"可运行任务数"，40 个节点/900+ 线程下会
        # 远大于核数，拿它除核数当占用率会显示成 150%+ 的假过载。
        cur = _read_cpu_times()
        prev = self._cpu_prev
        self._cpu_prev = cur
        busy_pct = None
        if cur and prev:
            d_total = cur[0] - prev[0]
            d_idle = cur[1] - prev[1]
            if d_total > 0:
                busy_pct = round(100.0 * (1.0 - d_idle / d_total), 1)

        # 底盘诊断 -> 结构化字段。诊断里的值全是字符串，这里统一转类型，
        # 转换失败（含固件侧报的 'None'）一律给 None，不要塞 'None' 给前端。
        diag = self._diag_values
        if diag:
            batt_v = _as_float(diag.get('batt_v'), None)
            power = {
                'batt_mv': _as_int(diag.get('batt_mv'), None),
                'batt_v': None if batt_v is None else round(batt_v, 2),
                'batt_pct': _as_int(diag.get('batt_pct'), None),
            }
            chassis = {
                'state': diag.get('state'),
                'flags': diag.get('flags'),
                'fault_code': diag.get('fault_code'),
                'reset_reason': diag.get('reset_reason'),
                'link_alive': str(diag.get('link_alive', '')).lower() == 'true',
                'us_age_ms': _as_int(diag.get('us_age_ms'), None),
                'imu_age_ms': _as_int(diag.get('imu_age_ms'), None),
                'gps_fix': _as_int(diag.get('gps_fix'), None),
                'gps_sat': _as_int(diag.get('gps_sat'), None),
                'speed_left_mmps': _as_int(diag.get('speed_left_mmps'), None),
                'speed_right_mmps': _as_int(diag.get('speed_right_mmps'), None),
                'level': self._diag_level,
                'message': self._diag_message,
            }
        else:
            # 还没收到过诊断帧：底盘驱动没起来，或话题名不匹配
            power = None
            chassis = None

        payload = {
            'device_id': self.device_id,
            'ts': time.time(),
            'mqtt_connected': self.mqtt.is_connected(),
            'mode': self._mode,
            'estop': self._estop or self._hardware_estop,
            'teleop': self._teleop,
            'paused': self._paused,
            'active_goal': self._active_kind or None,
            'pose': self._pose_payload(),
            'sensors': self._sensors_payload(),
            'power': power,
            'chassis': chassis,
            'net': {
                'iface': iface,
                'ip': _read_iface_ip(iface),
                # 4G 拨号后接口叫 wwan0（QMI）或 ppp0（PPP），两种都算蜂窝
                'cellular': bool(_cellular_ip()),
                'cellular_ip': _cellular_ip(),
            },
            'cpu': {
                'load1': None if load1 is None else round(load1, 2),
                'cores': os.cpu_count(),
                'busy_pct': busy_pct,
                'procs_running': _read_procs_running(),
                'temp_c': _read_temp_c(),
            },
            'mem': {'total_mb': mem_total, 'used_pct': mem_used_pct},
            'disk_used_pct': disk_pct,
        }
        self.mqtt.publish(self.topic_telemetry, payload)


def main(args=None):
    rclpy.init(args=args)
    node = RemoteBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.mqtt.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
