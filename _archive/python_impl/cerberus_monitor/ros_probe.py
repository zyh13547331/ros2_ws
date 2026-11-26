#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""控制台侧的 ROS 探针 + 建图进程管理（只在车上跑，需要已 source ROS 环境）。

为什么单独一个进程，而塞进 panel.py
------------------------------------
panel.py 是纯 MQTT + 标准库，能在没有 ROS 的开发机上预览 UI，也能远程跑。
建图控制要的是「本机 ROS」：订阅 /map、查 TF、起停 ros2 launch、读写地图文件、
枚举节点/话题/服务。这些只有在车上、source 过 setup.bash 的进程里才有意义。
拆开之后：
  * panel.py 保持零 ROS 依赖；通过 HTTP 反代 /probe/* 调本进程，浏览器无 CORS。
  * 本进程崩了不影响网页遥控/遥测（MQTT 链路独立）。

链路
----
  浏览器 --HTTP--> panel.py --/probe/*--> 本进程(127.0.0.1) --rclpy/subprocess--> ROS

接口（全部 JSON，除 /map.png 是 image/png）
--------------------------------------------
  GET  /status            建图是否在跑、后端、/map 是否新鲜、已存地图列表
  GET  /map.png           当前 /map 栅格图（叠加车位姿），无图时返回占位
  POST /mapping/start     {backend, use_task, task_mode} 起 mapping.launch.py
  POST /mapping/stop      停掉本进程拉起的建图进程组
  POST /map/save          {name} 调 save_map.py 保存栅格图 + posegraph
  POST /map/delete        {name} 删除 maps/<name>.* 一套文件
  GET  /system            节点 / 话题 / 服务清单 + 关键传感器频率

安全
----
  * 只监听 127.0.0.1；远程访问必须经 panel.py 反代（panel 自己控制暴露范围）。
  * 地图 name 做了白名单校验，杜绝路径穿越（name 只能是文件名，不能带 / 或 ..）。
  * 建图进程用 start_new_session 起独立进程组，stop 时对整组发 SIGINT，
    等价于在 launch 终端按 Ctrl+C，让 ros2 launch 自己优雅收尾。
"""

import argparse
import json
import math
import os
import re
import signal
import shlex
import subprocess
import sys
import tempfile
import threading
import time
import urllib.parse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

try:
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy, QoSProfile, ReliabilityPolicy)
    from nav_msgs.msg import OccupancyGrid, Odometry
    from sensor_msgs.msg import CameraInfo, LaserScan, BatteryState
    from std_msgs.msg import String
    from geometry_msgs.msg import Twist
except ImportError as exc:                       # pragma: no cover
    sys.stderr.write(
        'ros_probe 需要 ROS 环境：先 source /opt/ros/humble/setup.bash 和 '
        '~/ros2_ws/install/setup.bash（%s）\n' % exc)
    raise

try:
    from tf2_ros import Buffer, TransformListener
    _HAS_TF2 = True
except Exception:                                # noqa: BLE001
    _HAS_TF2 = False


MAPS_DIR = os.path.expanduser('~/ros2_ws/src/cerberus_mapping/maps')
WS_DIR = os.path.expanduser('~/ros2_ws')
SAVE_MAP = os.path.join(WS_DIR, 'save_map.py')
NAME_RE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.\-]{0,63}$')

# 开机自启的整机定位导航栈（systemd）。建图要占同一个雷达产口和
# odom->base TF，起建图前必须先停它，停建图后恢复，否则双进程抢串口/双 TF。
DEFAULT_STACK_UNIT = 'cerberus-stack.service'
DEFAULT_MODULES_FILE = '/etc/default/cerberus-modules'
MODULE_DEFAULTS = {
    'use_camera': True,
    'use_lidar': True,
    'use_vision': True,
    'use_navigation': True,
    'task_mode': 'idle',
    # 跟随走全局(Nav2 绕障)还是局部(P 控)。仅 task_mode=follow 时生效。
    'follow_force_nav2': True,
}
MODULE_BOOLEAN_KEYS = tuple(k for k in MODULE_DEFAULTS if k != 'task_mode')

# 建图后端到 mapping.launch.py 的映射；只暴露 slam_toolbox（控制台保存地图依赖它）
ALLOWED_BACKENDS = ('slam_toolbox', 'cartographer')


def _now():
    return time.time()


# ------------------------------------------------------------------ ROS 侧

class Probe(Node):
    """订阅建图/定位需要的 ROS 数据，并维护建图进程与整机栈服务的互斥。

    所有回调只更新内存里的最新值（rclpy 单线程 spin），HTTP 线程读快照。
    """

    def __init__(self, stack_unit=DEFAULT_STACK_UNIT, restore_stack=True,
                 modules_file=DEFAULT_MODULES_FILE):
        super().__init__('ros_probe')
        self.stack_unit = stack_unit
        self.modules_file = modules_file
        self.restore_stack = restore_stack
        self._restore_after = restore_stack
        self._lock = threading.Lock()
        self._map_msg = None          # 最近一帧 OccupancyGrid
        self._map_at = 0.0
        self._odom = None
        self._odom_at = 0.0
        self._batt = None
        self._batt_at = 0.0
        self._mode = ''
        # 话题频率窗口：topic -> deque[单调时刻]
        self._stamps = {
            '/scan': deque(maxlen=64),
            '/odom': deque(maxlen=64),
            '/camera/color/image_raw': deque(maxlen=64),
        }
        self._mapping_proc = None     # 本进程拉起的建图 Popen
        self._mapping_args = ''
        self._save_job = None         # 正在跑的 save_map 子进程
        self._save_log = ''
        self._save_at = 0.0

        self.tf_buffer = Buffer() if _HAS_TF2 else None
        self.tf_listener = TransformListener(self.tf_buffer, self) \
            if _HAS_TF2 else None

        map_qos = QoSProfile(depth=1,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(BatteryState, '/battery_state',
                                 self._on_batt, 10)
        self.create_subscription(String, '/cerberus/mode/state',
                                 self._on_mode, 10)
        scan_qos = QoSProfile(depth=1,
                              reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, '/scan',
                                 lambda m: self._tick('/scan'), scan_qos)
        # 相机帧率用 camera_info（每帧一条、约百字节）测，不订 image_raw：
        # 订整帧 640x480x3 图（~900KB×12Hz）会给本已满载的板子凭空加一路
        # DDS 拷贝+反序列化。camera_info 与 image 同频，测出来一样准。
        info_qos = QoSProfile(depth=1,
                              reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CameraInfo, '/camera/color/camera_info',
                                 lambda m: self._tick('/camera/color/image_raw'),
                                 info_qos)
        # /odom 频率也单独计一次（_on_odom 里）

    # ---- 回调 ----
    def _on_map(self, msg):
        with self._lock:
            self._map_msg = msg
            self._map_at = _now()

    def _on_odom(self, msg):
        with self._lock:
            self._odom = msg
            self._odom_at = _now()
        self._tick('/odom')

    def _on_batt(self, msg):
        with self._lock:
            self._batt = {'voltage': float(msg.voltage),
                          'percentage': float(msg.percentage)}
            self._batt_at = _now()

    def _on_mode(self, msg):
        with self._lock:
            self._mode = str(msg.data).strip().lower()

    def _tick(self, topic):
        d = self._stamps.get(topic)
        if d is not None:
            d.append(time.monotonic())

    def _hz(self, topic, window=5.0):
        d = self._stamps.get(topic)
        if not d:
            return None
        t0 = time.monotonic() - window
        n = sum(1 for t in d if t >= t0)
        return round(n / window, 1) if n else 0.0

    # ---- 整机栈服务（systemd）----
    def _systemctl(self, *args, timeout=40):
        try:
            return subprocess.run(
                ['systemctl', *args], capture_output=True, text=True,
                timeout=timeout)
        except Exception as exc:                 # noqa: BLE001
            r = subprocess.CompletedProcess(args, 1, '', str(exc))
            return r

    def stack_active(self):
        r = self._systemctl('is-active', '--quiet', self.stack_unit,
                            timeout=8)
        return r.returncode == 0

    def _ensure_stack_stopped(self):
        """建图前释放雷达串口/TF：停掉 cerberus-stack，等它真退出。"""
        if not self.stack_active():
            return True, ''
        self._systemctl('stop', self.stack_unit)
        for _ in range(30):
            if not self.stack_active():
                # udev 串口节点重新可用还要一瞬，给 launch 里的底盘留点时间
                time.sleep(1.5)
                return True, ''
            time.sleep(1.0)
        return False, '%s 停止超时，未启动建图（避免抢串口）' % self.stack_unit

    def _restore_stack(self):
        if self._systemctl('start', self.stack_unit).returncode != 0:
            self.get_logger().warning(
                '%s 恢复失败，需手动 systemctl start' % self.stack_unit)

    def module_state(self):
        state = dict(MODULE_DEFAULTS)
        try:
            with open(self.modules_file, 'r', encoding='utf-8') as handle:
                for line in handle:
                    if not line.startswith('MODULE_ARGS='):
                        continue
                    values = shlex.split(line.split('=', 1)[1])
                    if len(values) != 1:
                        continue
                    for item in values[0].split():
                        key, sep, value = item.partition(':=')
                        if not sep or key not in state:
                            continue
                        if key == 'task_mode' and value in ('idle', 'follow'):
                            state[key] = value
                        elif key in MODULE_BOOLEAN_KEYS and value in (
                                'true', 'false'):
                            state[key] = value == 'true'
        except (OSError, ValueError):
            pass
        return state

    def _write_module_state(self, state):
        directory = os.path.dirname(self.modules_file) or '.'
        os.makedirs(directory, exist_ok=True)
        args = ['%s:=%s' % (key, str(value).lower())
                for key, value in state.items()]
        fd, tmp = tempfile.mkstemp(prefix='.cerberus-modules-', dir=directory)
        try:
            with os.fdopen(fd, 'w', encoding='utf-8') as handle:
                handle.write('MODULE_ARGS="%s"\n' % ' '.join(args))
            os.chmod(tmp, 0o644)
            os.replace(tmp, self.modules_file)
        except Exception:
            try:
                os.unlink(tmp)
            except OSError:
                pass
            raise

    def set_modules(self, updates):
        if not isinstance(updates, dict) or not updates:
            return False, '没有可应用的模块设置'
        if set(updates) - set(MODULE_DEFAULTS):
            return False, '包含不支持的模块设置'
        state = self.module_state()
        for key, value in updates.items():
            if key == 'task_mode':
                if value not in ('idle', 'follow'):
                    return False, '启动模式只支持 idle 或 follow'
            elif not isinstance(value, bool):
                return False, '%s 必须是布尔值' % key
            state[key] = value
        if state['use_vision'] and not state['use_camera']:
            return False, '视觉依赖相机：请同时开启相机，或关闭视觉'
        if state['use_navigation'] and not state['use_lidar']:
            return False, '导航依赖激光雷达：请同时开启雷达，或关闭导航'
        # 跟随：全局/局部都由 follow_force_nav2 决定 Nav2 启停（bringup 会据此
        # 强制 use_navigation），所以这里只校验两种跟随都需要的传感器：
        # 相机、雷达、视觉。导航不强制（局部跟随本来就不开）。
        if state['task_mode'] == 'follow' and not all(
                state[key] for key in (
                    'use_camera', 'use_lidar', 'use_vision')):
            return False, '跟随启动需要相机、雷达、视觉开启'
        if self.mapping_running():
            return False, '建图正在运行；请先停止建图，再修改整机模块'
        try:
            self._write_module_state(state)
        except OSError as exc:
            return False, '保存模块设置失败：%s' % exc
        if self.stack_active():
            result = self._systemctl('restart', self.stack_unit, timeout=90)
            if result.returncode != 0:
                return False, '配置已保存，但整机重启失败：%s' % (
                    result.stderr.strip() or result.stdout.strip())
            return True, '配置已保存，整机栈正在重启并应用模块设置'
        return True, '配置已保存；整机栈当前未运行，启动时将应用'

    def control_stack(self, action):
        if action not in ('start', 'stop'):
            return False, '不支持的整机操作'
        if self.mapping_running():
            return False, '建图正在运行；请先停止建图，再操作整机栈'
        result = self._systemctl(action, self.stack_unit, timeout=90)
        if result.returncode != 0:
            return False, '%s 整机栈失败：%s' % (
                '启动' if action == 'start' else '停止',
                result.stderr.strip() or result.stdout.strip())
        return True, '整机栈%s命令已完成' % ('启动' if action == 'start' else '停止')

    # ---- 建图进程 ----
    def start_mapping(self, backend, use_task, task_mode, rviz,
                      restore_stack=None):
        if restore_stack is None:
            restore_stack = self.restore_stack
        with self._lock:
            if self._mapping_proc is not None and \
                    self._mapping_proc.poll() is None:
                return False, '建图已在运行（先停止再重开）'
            if self._pgrep_mapping():
                return False, ('检测到已在运行的 mapping.launch.py'
                               '（可能是探针重启后的孤儿），先点"停止建图"清理')
            self._restore_after = bool(restore_stack)
        if restore_stack:
            ok, why = self._ensure_stack_stopped()
            if not ok:
                return False, why
        elif self.stack_active():
            return False, ('整机栈 %s 正在运行（占着雷达与 odom TF）；'
                           '勾上"建图后恢复整机栈"或先手动 systemctl stop'
                           % self.stack_unit)
        cmd = ['ros2', 'launch', 'cerberus_mapping', 'mapping.launch.py',
               'backend:=%s' % backend,
               'use_task:=%s' % ('true' if use_task else 'false'),
               'task_mode:=%s' % task_mode,
               'rviz:=%s' % ('true' if rviz else 'false')]
        log_path = '/tmp/cerberus_mapping.log'
        try:
            log = open(log_path, 'w')
            proc = subprocess.Popen(
                cmd, cwd=WS_DIR, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True)
        except Exception as exc:                 # noqa: BLE001
            if restore_stack:
                self._restore_stack()
            return False, '启动失败：%s' % exc
        with self._lock:
            self._mapping_proc = proc
            self._mapping_args = ' '.join(cmd[3:])
        return True, '建图启动中（分步上电，约 %ds 后出图），日志 %s%s' % (
            24 if not rviz else 30, log_path,
            '；已暂停整机栈，建图结束后自动恢复' if restore_stack else '')

    def mapping_running(self):
        proc = self._mapping_proc
        if proc is not None and proc.poll() is None:
            return True
        # 探针重启后内存句柄丢失，但 mapping 用了 start_new_session 会变成
        # 孤儿继续跑：用 pgrep 实查，否则 UI 显示"未运行"而雷达还被占着
        return bool(self._pgrep_mapping())

    def _pgrep_mapping(self):
        try:
            r = subprocess.run(['pgrep', '-f', 'mapping.launch.py'],
                               capture_output=True, text=True, timeout=5)
            return [int(x) for x in r.stdout.split()]
        except Exception:                        # noqa: BLE001
            return []

    def stop_mapping(self, restore_stack=None):
        if restore_stack is None:
            restore_stack = self._restore_after
        with self._lock:
            proc = self._mapping_proc
            self._mapping_proc = None
        if proc is None or proc.poll() is not None:
            # 内存里没有句柄：可能是探针重启后的孤儿，也可能是真没在跑
            orphans = self._pgrep_mapping()
            if not orphans:
                if restore_stack and not self.stack_active():
                    time.sleep(3.0)
                    self._restore_stack()
                    return True, '建图进程已不在；整机栈恢复中'
                return False, '当前没有由控制台拉起的建图进程'
            for pid in orphans:
                try:
                    os.kill(pid, signal.SIGINT)
                except (ProcessLookupError, PermissionError):
                    pass
            time.sleep(5.0)
            for pid in self._pgrep_mapping():    # SIGINT 没退干净的补刀
                try:
                    os.kill(pid, signal.SIGKILL)
                except (ProcessLookupError, PermissionError):
                    pass
            time.sleep(2.0)
            if restore_stack:
                self._restore_stack()
                return True, '已清理孤儿建图进程，整机栈恢复中'
            return True, '已清理孤儿建图进程（整机栈保持停止）'
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        except (ProcessLookupError, PermissionError):
            try:
                proc.terminate()
            except Exception:                    # noqa: BLE001
                pass
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:                    # noqa: BLE001
                proc.kill()
        # 等雷达驱动自己释放串口再拉整机栈，否则 stack 里的底盘 bind 失败
        time.sleep(3.0)
        if restore_stack:
            self._restore_stack()
            return True, ('建图已停止，整机栈恢复中（定位需 ~30s 收敛；'
                          '若刚才在建图，记得先保存地图）')
        return True, ('建图已停止（整机栈保持停止，需要时手动 systemctl start %s）'
                      % self.stack_unit)

    def mapping_running(self):
        proc = self._mapping_proc
        return proc is not None and proc.poll() is None

    # ---- 保存地图 ----
    def save_map(self, name):
        if not NAME_RE.match(name or ''):
            return False, '地图名不合法（只允许字母数字和 _.-，不能含路径）'
        with self._lock:
            if self._save_job is not None and self._save_job.poll() is None:
                return False, '上一次保存还没结束'
        prefix = os.path.join(MAPS_DIR, name)
        try:
            job = subprocess.Popen(
                [sys.executable, SAVE_MAP, prefix],
                cwd=WS_DIR, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, text=True)
        except Exception as exc:                 # noqa: BLE001
            return False, '调用 save_map.py 失败：%s' % exc
        with self._lock:
            self._save_job = job
            self._save_log = ''
            self._save_at = _now()
        threading.Thread(target=self._drain_save, args=(job,),
                         daemon=True).start()
        return True, '保存已开始（栅格图 + posegraph），稍后查 /status'

    def _drain_save(self, job):
        out = []
        for line in job.stdout:
            out.append(line)
            with self._lock:
                self._save_log = ''.join(out)[-4000:]
                self._save_at = _now()
        job.wait()
        with self._lock:
            self._save_log = ''.join(out)[-4000:]
            self._save_at = _now()

    def save_state(self):
        with self._lock:
            job = self._save_job
            log = self._save_log
            at = self._save_at
        if job is None:
            return {'running': False, 'code': None, 'log': '', 'age': None}
        code = job.poll()
        return {'running': code is None,
                'code': code, 'log': log,
                'age': round(_now() - at, 1) if at else None}

    # ---- 地图文件 ----
    @staticmethod
    def list_maps():
        if not os.path.isdir(MAPS_DIR):
            return []
        out = {}
        for fn in sorted(os.listdir(MAPS_DIR)):
            base, ext = os.path.splitext(fn)
            if ext not in ('.pgm', '.yaml', '.posegraph', '.data'):
                continue
            rec = out.setdefault(base, {'name': base, 'files': [],
                                        'has_grid': False, 'has_posegraph': False})
            rec['files'].append(fn)
            if ext in ('.pgm', '.yaml'):
                rec['has_grid'] = True
            if ext == '.posegraph':
                rec['has_posegraph'] = True
            try:
                rec['mtime'] = max(rec.get('mtime', 0),
                                   os.path.getmtime(os.path.join(MAPS_DIR, fn)))
            except OSError:
                rec.setdefault('mtime', 0)
        maps = list(out.values())
        for m in maps:
            m['mtime'] = round(m.get('mtime', 0))
        maps.sort(key=lambda m: m['mtime'], reverse=True)
        return maps

    def delete_map(self, name):
        if not NAME_RE.match(name or ''):
            return False, '地图名不合法'
        removed = []
        for ext in ('.pgm', '.yaml', '.posegraph', '.data'):
            p = os.path.join(MAPS_DIR, name + ext)
            if os.path.isfile(p):
                try:
                    os.remove(p)
                    removed.append(name + ext)
                except OSError as exc:
                    return False, '删除失败：%s' % exc
        if not removed:
            return False, '没有找到地图 %s 的任何文件' % name
        return True, '已删除：%s' % ', '.join(removed)

    # ---- 系统清单 ----
    def system(self):
        nodes = sorted(set(self.get_node_names()))
        topics = self.get_topic_names_and_types()
        services = self.get_service_names_and_types()
        with self._lock:
            mode = self._mode
            batt = dict(self._batt) if self._batt else None
            batt_at = self._batt_at
        return {
            'node_count': len(nodes),
            'nodes': [n for n in nodes if not n.startswith('/ros_probe')],
            'topic_count': len(topics),
            'topics': [{'name': n, 'types': t} for n, t in sorted(topics)],
            'service_count': len(services),
            'services': sorted(n for n, _ in services),
            'mode': mode,
            'battery': batt,
            'battery_age': round(_now() - batt_at, 1) if batt_at else None,
            'rates': {'scan_hz': self._hz('/scan'),
                      'odom_hz': self._hz('/odom'),
                      'camera_hz': self._hz('/camera/color/image_raw')},
            'mapping_running': self.mapping_running(),
            'map_age': round(_now() - self._map_at, 1) if self._map_at else None,
        }

    # ---- 地图快照（给渲染用，取一次锁） ----
    def map_snapshot(self):
        with self._lock:
            return self._map_msg, self._map_at, self._odom, self._odom_at


# ------------------------------------------------------------------ PNG 编码

def _encode_png(rgb):
    """(H,W,3) uint8 -> PNG 字节，只用 zlib，不依赖 PIL。"""
    import struct
    import zlib
    h, w, _ = rgb.shape
    raw = bytearray()
    for y in range(h):
        raw.append(0)                       # filter type 0 (None)
        raw += rgb[y].tobytes()             # 该行 (w,3) -> w*3 字节
    comp = zlib.compress(bytes(raw), 6)

    def chunk(tag, data):
        c = struct.pack('>I', len(data)) + tag + data
        c += struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff)
        return c

    png = b'\x89PNG\r\n\x1a\n'
    png += chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
    png += chunk(b'IDAT', comp)
    png += chunk(b'IEND', b'')
    return png


def _render_map_png(node, scale=1):
    grid, map_at, odom, odom_at = node.map_snapshot()
    if grid is None:
        img = np.full((40, 160, 3), 22, np.uint8)
        return _encode_png(img), {'has_map': False}

    info = grid.info
    w, h = info.width, info.height
    res = info.resolution
    ox, oy = info.origin.position.x, info.origin.position.y
    data = np.asarray(grid.data, dtype=np.int16).reshape(h, w)

    img = np.zeros((h, w, 3), np.uint8)
    img[:, :] = (205, 205, 205)            # unknown -> 灰
    img[data <= 25] = (250, 250, 250)      # free -> 近白
    img[data >= 65] = (30, 34, 44)         # occupied -> 深色

    # 车位姿：优先 TF map->base_footprint，退化用 /odom（仅建图模式）
    pose = _lookup_pose(node, ox, oy, res, w, h, odom, odom_at)
    if pose:
        _draw_robot(img, pose, res)

    # 整数倍最近邻放大：小图(269x356)在卡片/全屏里清楚不糊。scale=1 时不放大。
    if scale and scale > 1:
        img = np.repeat(np.repeat(img, scale, axis=0), scale, axis=1)

    return _encode_png(img), {
        'has_map': True, 'width': w, 'height': h,
        'resolution': round(res, 4),
        'origin': [round(ox, 2), round(oy, 2)],
        'age': round(_now() - map_at, 1) if map_at else None,
        'robot': pose,
    }


def _lookup_pose(node, ox, oy, res, w, h, odom, odom_at):
    """返回车在地图像素坐标 (px, py, yaw)，找不到返回 None（绝不画错位置）。

    旧实现的坑：map->base TF 用 0.2s 阻塞超时，满载板子上经常查不到就退回
    /odom 坐标——但定位模式下 odom 原点≠map 原点，于是车点被画到错误角落。
    现在：非阻塞取最新 TF；偶发缺帧用 2s 内缓存兜；只有建图模式（map≈odom）
    才允许退化到 /odom，定位模式宁可空着也不画错。
    """
    yaw_pose = _tf_map_base(node)
    if yaw_pose is not None:
        node._pose_cache = (yaw_pose, _now())
    else:
        cache = getattr(node, '_pose_cache', None)
        if cache is not None and _now() - cache[1] < 2.0:
            yaw_pose = cache[0]
    if yaw_pose is not None:
        return _world_to_px(yaw_pose[0], yaw_pose[1], yaw_pose[2],
                            ox, oy, res, w, h)
    # 建图模式：map 由 slam_toolbox 从 odom 起，两者近似重合，可用 /odom 兜底
    if node.mapping_running() and odom is not None \
            and (_now() - odom_at) < 3.0:
        p = odom.pose.pose.position
        q = odom.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return _world_to_px(p.x, p.y, yaw, ox, oy, res, w, h)
    return None


def _tf_map_base(node):
    """返回车在 map 系的 (x, y, yaw)；取不到返回 None。

    坑：直接 lookup_transform('map','base_footprint', Time()) 在本系统会报
    extrapolation——map->odom（slam_toolbox 低频发）和 odom->base（EKF 30Hz）
    时间戳不对齐，tf2 拼接时要外推就失败。改成两段各取自己 latest（不外推），
    再手动复合 T_map_base = T_map_odom ⊗ T_odom_base。map->odom 收敛后近乎恒定，
    两段最新时间戳的微小错配对显示车位完全无影响。
    """
    if node.tf_buffer is None:
        return None
    t_mo = _tf_latest(node, 'map', 'odom')
    if t_mo is None:
        # map->odom 缺失时试整链直查（建图初期 slam_toolbox 可能直接给 map->base）
        direct = _tf_latest(node, 'map', 'base_footprint') or \
            _tf_latest(node, 'map', 'base_link')
        return _to_xyaw(direct) if direct else None
    base = _tf_latest(node, 'odom', 'base_footprint') or \
        _tf_latest(node, 'odom', 'base_link')
    if base is None:
        return None
    return _compose(t_mo, base)


def _to_xyaw(t):
    """单个变换 7 元组 -> (x, y, yaw)。"""
    x, y, _z, qx, qy, qz, qw = t
    return (x, y, math.atan2(2.0 * (qw * qz + qx * qy),
                             1.0 - 2.0 * (qy * qy + qz * qz)))


def _tf_latest(node, a, b):
    """取 a->b 的最新变换，返回 (x,y,z,qx,qy,qz,qw)；缺则 None。零超时=latest。"""
    try:
        tfm = node.tf_buffer.lookup_transform(a, b, rclpy.time.Time())
        t = tfm.transform.translation
        q = tfm.transform.rotation
        return (t.x, t.y, t.z, q.x, q.y, q.z, q.w)
    except Exception:                        # noqa: BLE001 - 缺该变换是常态
        return None


def _compose(t1, t2):
    """复合两个变换 T1∘T2（先 T2 后 T1 作用），返回 (x, y, yaw)。

    只用 yaw（差速车 roll/pitch≈0），但四元数按完整 xyzw 相乘保证正确。
    """
    x1, y1, _z1, ax, ay, az, aw = t1
    x2, y2, z2, _bx, _by, _bz, _bw = t2
    # q = qa ⊗ qb
    qw = aw * _bw - ax * _bx - ay * _by - az * _bz
    qx = aw * _bx + ax * _bw + ay * _bz - az * _by
    qy = aw * _by - ax * _bz + ay * _bw + az * _bx
    qz = aw * _bz + ax * _by - ay * _bx + az * _bw
    # p = pa + R(qa)·pb，罗德里格斯式 v' = v + 2w(qv×v) + 2(qv×(qv×v))
    cx = ay * z2 - az * y2
    cy = az * x2 - ax * z2
    cz = ax * y2 - ay * x2
    rx = x2 + 2.0 * (aw * cx + (ay * cz - az * cy))
    ry = y2 + 2.0 * (aw * cy + (az * cx - ax * cz))
    px = x1 + rx
    py = y1 + ry
    yaw = math.atan2(2.0 * (qw * qz + qx * qy),
                     1.0 - 2.0 * (qy * qy + qz * qz))
    return (px, py, yaw)


def _dur(sec):
    from rclpy.duration import Duration
    return Duration(seconds=sec)


def _world_to_px(x, y, yaw, ox, oy, res, w, h):
    px = (x - ox) / res
    py = (h - 1) - (y - oy) / res            # PNG 第 0 行在顶部，世界 y 向上
    if not (0 <= px < w and 0 <= py < h):
        return None
    return (px, py, yaw)


def _draw_robot(img, pose, res, radius_m=0.22):
    px, py, yaw = pose
    r = max(3, int(round(radius_m / res)))
    h, w, _ = img.shape
    cx, cy = int(round(px)), int(round(py))
    color = (60, 160, 255)
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy <= r * r:
                x, y = cx + dx, cy + dy
                if 0 <= x < w and 0 <= y < h:
                    img[y, x] = color
    # 朝向指示：从圆心沿 yaw 画一段（世界 +x 朝上=图像 -y）
    fx = cx + int(round((r + 6) * math.sin(yaw)))
    fy = cy - int(round((r + 6) * math.cos(yaw)))
    steps = max(abs(fx - cx), abs(fy - cy), 1)
    for i in range(steps + 1):
        x = int(round(cx + (fx - cx) * i / steps))
        y = int(round(cy + (fy - cy) * i / steps))
        if 0 <= x < w and 0 <= y < h:
            img[y, x] = (255, 255, 255)


# ------------------------------------------------------------------ HTTP

STATE = {'probe': None, 'allow_control': True}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def _json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def _png(self, data):
        self.send_response(200)
        self.send_header('Content-Type', 'image/png')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def _body(self):
        n = int(self.headers.get('Content-Length') or 0)
        try:
            return json.loads(self.rfile.read(n) or b'{}')
        except ValueError:
            return {}

    def _guard(self):
        if not STATE['allow_control']:
            self._json({'ok': False, 'message': '控制已禁用（只读模式）'}, 403)
            return False
        return True

    def do_GET(self):                          # noqa: N802
        path = urllib.parse.urlparse(self.path).path
        node = STATE['probe']
        if path == '/status':
            self._json({
                'ok': True,
                'mapping_running': node.mapping_running(),
                'mapping_args': node._mapping_args,
                'stack_active': node.stack_active(),
                'stack_unit': node.stack_unit,
                'modules': node.module_state(),
                'tf2': _HAS_TF2,
                'maps': node.list_maps(),
                'save': node.save_state(),
                'map_age': round(_now() - node._map_at, 1)
                if node._map_at else None,
            })
        elif path == '/system':
            self._json(node.system())
        elif path == '/modules':
            self._json({'ok': True, 'modules': node.module_state(),
                        'stack_active': node.stack_active(),
                        'mapping_running': node.mapping_running()})
        elif path == '/map.png':
            try:
                qs = urllib.parse.parse_qs(
                    urllib.parse.urlparse(self.path).query)
                scale = max(1, min(6, int((qs.get('scale') or ['1'])[0])))
                png, _meta = _render_map_png(node, scale)
                self._png(png)
            except Exception as exc:           # noqa: BLE001
                self._json({'ok': False, 'message': '渲染失败：%s' % exc}, 500)
        else:
            self._json({'ok': False, 'message': 'not found'}, 404)

    def do_POST(self):                         # noqa: N802
        if not self._guard():
            return
        path = urllib.parse.urlparse(self.path).path
        body = self._body()
        node = STATE['probe']
        try:
            if path == '/mapping/start':
                backend = str(body.get('backend', 'slam_toolbox'))
                if backend not in ALLOWED_BACKENDS:
                    self._json({'ok': False,
                                'message': '不支持的后端 %s' % backend}, 400)
                    return
                ok, msg = node.start_mapping(
                    backend,
                    bool(body.get('use_task', False)),
                    str(body.get('task_mode', 'idle')),
                    bool(body.get('rviz', False)),
                    restore_stack=bool(body.get('restore_stack', True)))
            elif path == '/mapping/stop':
                rs = body.get('restore_stack')
                ok, msg = node.stop_mapping(
                    restore_stack=None if rs is None else bool(rs))
            elif path == '/map/save':
                ok, msg = node.save_map(str(body.get('name', '')))
            elif path == '/map/delete':
                ok, msg = node.delete_map(str(body.get('name', '')))
            elif path == '/modules':
                ok, msg = node.set_modules(body.get('modules'))
            elif path in ('/stack/start', '/stack/stop'):
                ok, msg = node.control_stack(path.rsplit('/', 1)[-1])
            else:
                self._json({'ok': False, 'message': 'not found'}, 404)
                return
        except Exception as exc:               # noqa: BLE001
            self._json({'ok': False, 'message': '内部错误：%s' % exc}, 500)
            return
        self._json({'ok': ok, 'message': msg}, 200 if ok else 409)


def _spin(node):
    # 必须用阻塞的 rclpy.spin()，不要写 while ok(): spin_once(timeout_sec=0.05)。
    # 实测后者在 Humble + Fast DDS 上不会真正睡在 rmw_wait 里，而是退化成忙等：
    # 这条线程常年占 13.5% CPU（py-spy 栈停在
    # rclpy/executors.py:_wait_for_ready_callbacks），板子 3 核、本来就在满载跑。
    # 阻塞 spin 一样是收到消息就处理，不存在“响应更慢”的问题。
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass


def main():
    ap = argparse.ArgumentParser(description='Cerberus 控制台 ROS 探针')
    ap.add_argument('--host', default='127.0.0.1',
                    help='监听地址；只应本机或经 panel 反代')
    ap.add_argument('--port', type=int, default=8095)
    ap.add_argument('--read-only', action='store_true',
                    help='只允许查询，禁用起停建图/保存/删除')
    ap.add_argument('--stack-unit', default=DEFAULT_STACK_UNIT,
                    help='建图时互斥停/恢复的整机栈 systemd 单元')
    ap.add_argument('--modules-file', default=DEFAULT_MODULES_FILE,
                    help='网页管理的整机模块设置文件')
    ap.add_argument('--no-restore-stack', action='store_true',
                    help='停建图后不自动拉起整机栈（默认自动恢复）')
    args = ap.parse_args()

    if not rclpy.ok():
        rclpy.init()
    node = Probe(stack_unit=args.stack_unit,
                 restore_stack=not args.no_restore_stack,
                 modules_file=args.modules_file)
    STATE['probe'] = node
    STATE['allow_control'] = not args.read_only

    threading.Thread(target=_spin, args=(node,), daemon=True).start()
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print('ros_probe 已启动：http://%s:%d  (maps=%s, tf2=%s)'
          % (args.host, args.port, MAPS_DIR, _HAS_TF2))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        # 退出时顺手停掉自己拉起的建图，别留孤儿进程
        try:
            node.stop_mapping()
        except Exception:                      # noqa: BLE001
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
