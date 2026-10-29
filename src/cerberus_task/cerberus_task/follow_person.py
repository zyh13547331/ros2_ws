"""模式 1：跟随人搬货小车。

它是怎么"看见距离"的
--------------------
YOLO 只给 2D 框。要把人变成"前方 1.0m、偏左 8°"，有两条路，**两条都用**：

【主路】深度图 `/camera/depth/image_raw`
    在检测框的下半部（腿/躯干，避开头部后面的背景）取有效深度，取近端
    15% 分位数当目标表面距离。这是真三维信息，不受人站姿、个子高矮影响。

    注意用的是**深度图**而不是 `/camera/depth/points`：
      深度图 16UC1 640x480 = 614KB/帧 @10Hz = 6MB/s
      点云   PointCloud2 307200 点     = 5~10MB/帧 @10Hz = 50~100MB/s
    跟随只需要框里那几十个像素，没理由搬 30 万个点。而且点云是
    depth_image_proc 从深度图逐点转换出来的，本身还多一道 CPU。

【备路】单目 + 地面约束
    深度相机的有效范围是 0.6~8m，**人走到 0.5m 以内深度就丢点了**，而
    跟随场景里人走紧跟到半米太常见。所以留一手：人站在地上，检测框的
    底边就是脚踩地面的位置，配合相机高度（0.15m）和水平光轴就能反算：

        v_n = (y_bottom - cy) / fy      # 脚的像素在光轴下方多少个焦距
        dist = camera_height / v_n * hypot(x_n, 1)

    单目在 0.35~2.5m 准，3m 外脚点贴近画面中线、误差爆炸；
    深度在 0.6~4m 准，0.6m 内失效。两者覆盖区间正好互补。

实测来源可以在状态里看到：`d=1.02m(depth)` / `d=0.48m(ground)`。
单目分支的标定系数是 distance_scale（相机装歪了才需要动）。

控制律
------
    err_d = dist - follow_distance      # >0 表示人比自己远了，要前进
    err_a = bearing                     # >0 表示人在左边

  * 只前进不后退：倒车时车尾没有传感器，宁可停下等人绕回来
  * |err_a| > turn_first_angle：先原地转过来对准，别斜着冲
  * 其余情况 v 与 |err_a| 成反比，转弯越多前进越慢
  * 距离和角度双双落在死区 -> 完全停住（人站着不动车也不该抖）

安全
----
  * 前向 ±safety_arc_deg 内激光 < safety_stop -> 立刻停（人贴着车走时防撞）
  * 目标丢失 lost_timeout -> 停车；继续丢 search_timeout -> 原地慢转找人
  * 模式不是 follow -> 一帧 0 速度，然后彻底闭嘴（速度仲裁交给 mode_manager）
  * 雷达超时 -> 限速到 no_scan_speed_ratio 倍（不是完全不动：教学演示时
    雷达线松了也能演示跟随，但慢一倍总比撞上去好）

输出走 cmd_vel_follow，由 mode_manager 转发到 cmd_vel_mux。
本节点永远不直接写 cmd_vel —— 那是模式仲裁器的职责。
"""

import math
import time

import numpy as np
import rclpy
from cerberus_msgs.msg import DetectionArray, TaskStatus
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String


def _clamp(value, low, high):
    """把 value 夹到 [low, high]。"""
    return max(low, min(high, value))


class FollowPerson(Node):
    """跟随主目标（person）保持固定距离。"""

    def __init__(self):
        super().__init__('follow_person')

        # ---- 话题 ----
        self.declare_parameter('detections_topic', '/cerberus/detections')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        # 深度图（16UC1 或 32FC1）。bringup 里 depth_registration:=true，
        # 所以它已配准到彩色光学系，像素坐标和彩色图一一对应，
        # 检测框的 x_min/x_max/y_min/y_max 可以直接拿来裁 ROI。
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('mode_state_topic', '/cerberus/mode/state')
        # 专用速度话题，绝对不能是 cmd_vel：那样会和 Nav2 抢底盘
        self.declare_parameter('cmd_vel_topic', 'cmd_vel_follow')
        self.declare_parameter('status_topic', '/cerberus/task/status')

        # ---- 目标识别 ----
        # 只跟人。COCO 里 person 的 class_name 就是 'person'
        self.declare_parameter('target_class', 'person')
        self.declare_parameter('min_confidence', 0.45)
        # 目标框左右抖动的平滑系数：越小越稳、越大越跟手。
        # 20Hz 下 0.35 约等于 100ms 时间常数，走路的腿部摆动正好被滤掉
        self.declare_parameter('ema_alpha', 0.35)

        # ---- 几何标定 ----
        self.declare_parameter('follow_distance', 1.00)   # 期望保持 m
        self.declare_parameter('distance_deadband', 0.15)  # m
        self.declare_parameter('angle_deadband', 0.10)     # rad ≈ 5.7°
        # 相机离地高度 m，与 URDF 的 camera_z 保持一致
        self.declare_parameter('camera_height', 0.150)
        # 现场标定系数：读数偏小就调大。1.0 = 不修正
        self.declare_parameter('distance_scale', 1.0)
        # 超出这个范围视为无效帧（太近是误检，太远脚点已贴近画面中线、误差爆炸）
        self.declare_parameter('min_distance', 0.35)
        self.declare_parameter('max_distance', 4.0)

        # ---- 深度测距（主路）----
        # 关掉就只用单目地面法（相机不在或深度流有问题时的降级方式）
        self.declare_parameter('use_depth', True)
        # Astra Pro Plus 的深度就绪延迟：彩色图 20fps、深度 10fps，
        # 检测框和深度帧天然错开 0~100ms，所以容忍 0.5s 的陈旧度。
        # 再长就会出现"人已经走开了，车还在往老位置开"
        self.declare_parameter('depth_timeout', 0.5)
        # 16UC1 的单位换算：0.001 表示毫米 -> 米。驱动里 depth_scale:=1 时
        # 原始值就是毫米；若换驱动或看到读数大了 10 倍，先查这里
        self.declare_parameter('depth_units', 0.001)
        # 有效深度窗口。下限 0.6 是 Astra Pro Plus 的物理极限（再近红外
        # 三角测量失效，读数会变成 0 或 garbage），不是可以调低的东西
        self.declare_parameter('depth_min', 0.60)
        self.declare_parameter('depth_max', 6.0)
        # 只在检测框的下半部分取深度：头部上方/两侧是背景（墙、走廊尽头），
        # 它们比人远得多，会把中位数拉大
        self.declare_parameter('depth_roi_top_ratio', 0.45)
        # 近端分位数：人的背后总有东西，取 15% 分位相当于"最近的那片表面"，
        # 比直接取中位数更贴近真实的人体距离
        self.declare_parameter('depth_percentile', 15.0)
        # ROI 内有效点少于这个数就当这帧深度不可用（远处目标 + 黑衣服）
        self.declare_parameter('depth_min_points', 12)

        # ---- 控制 ----
        self.declare_parameter('k_linear', 1.20)      # (m/s)/m
        self.declare_parameter('k_angular', 1.50)     # (rad/s)/rad
        self.declare_parameter('max_linear', 0.15)    # 跟随比导航慢，安全
        self.declare_parameter('max_angular', 0.70)
        self.declare_parameter('turn_first_angle', 0.50)  # rad，超过先原地转
        self.declare_parameter('angle_slow', 0.60)        # rad，转弯降速的分母
        self.declare_parameter('control_rate', 20.0)

        # ---- 安全 ----
        self.declare_parameter('safety_arc_deg', 25.0)
        self.declare_parameter('safety_stop', 0.35)      # m
        self.declare_parameter('max_scan_range', 8.0)    # m
        self.declare_parameter('scan_timeout', 1.0)      # s
        # 雷达超时后的限速比例。1.0 = 照常跑，0.0 = 直接停
        self.declare_parameter('no_scan_speed_ratio', 0.5)

        # ---- 目标丢失后的行为 ----
        self.declare_parameter('lost_timeout', 2.0)     # s，超过判丢失
        self.declare_parameter('search_rotate', True)   # 丢失后原地转找人
        self.declare_parameter('search_timeout', 8.0)   # s，丢失多久开始转
        self.declare_parameter('search_angular', 0.45)  # rad/s

        self.target_class = str(
            self.get_parameter('target_class').value).strip().lower()
        self.min_confidence = float(
            self.get_parameter('min_confidence').value)
        self.ema_alpha = float(self.get_parameter('ema_alpha').value)
        self.follow_distance = float(
            self.get_parameter('follow_distance').value)
        self.distance_deadband = float(
            self.get_parameter('distance_deadband').value)
        self.angle_deadband = float(
            self.get_parameter('angle_deadband').value)
        self.camera_height = float(
            self.get_parameter('camera_height').value)
        self.distance_scale = float(
            self.get_parameter('distance_scale').value)
        self.min_distance = float(self.get_parameter('min_distance').value)
        self.max_distance = float(self.get_parameter('max_distance').value)
        self.use_depth = bool(self.get_parameter('use_depth').value)
        self.depth_timeout = float(
            self.get_parameter('depth_timeout').value)
        self.depth_units = float(self.get_parameter('depth_units').value)
        self.depth_min = float(self.get_parameter('depth_min').value)
        self.depth_max = float(self.get_parameter('depth_max').value)
        self.depth_roi_top = _clamp(float(
            self.get_parameter('depth_roi_top_ratio').value), 0.0, 0.95)
        self.depth_percentile = _clamp(float(
            self.get_parameter('depth_percentile').value), 0.0, 100.0)
        self.depth_min_points = int(
            self.get_parameter('depth_min_points').value)
        self.k_linear = float(self.get_parameter('k_linear').value)
        self.k_angular = float(self.get_parameter('k_angular').value)
        self.max_linear = float(self.get_parameter('max_linear').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        self.turn_first_angle = float(
            self.get_parameter('turn_first_angle').value)
        self.angle_slow = max(1e-3, float(
            self.get_parameter('angle_slow').value))
        self.control_rate = float(self.get_parameter('control_rate').value)
        self.safety_arc = math.radians(
            float(self.get_parameter('safety_arc_deg').value))
        self.safety_stop = float(self.get_parameter('safety_stop').value)
        self.max_scan_range = float(
            self.get_parameter('max_scan_range').value)
        self.scan_timeout = float(self.get_parameter('scan_timeout').value)
        self.no_scan_ratio = _clamp(
            float(self.get_parameter('no_scan_speed_ratio').value), 0.0, 1.0)
        self.lost_timeout = float(self.get_parameter('lost_timeout').value)
        self.search_rotate = bool(self.get_parameter('search_rotate').value)
        self.search_timeout = float(
            self.get_parameter('search_timeout').value)
        self.search_angular = float(
            self.get_parameter('search_angular').value)

        # ---- 运行时状态 ----
        # 相机内参 (fx, fy, cx, cy)，拿到 camera_info 之前不做任何测距
        self.intr = None
        # 平滑后的目标 (距离, 方位, 单调时刻)；None = 还没见过人
        self.target = None
        # 原始（未平滑）值，只用于日志对照，方便现场判断是不是滤波太重
        self.target_raw = None
        # 上一帧选中目标的横向像素中心，用于多人在场时锁定同一个人
        self._prev_u = None
        # 最近一次前方可用距离 (m, 单调时刻)
        self._scan = (None, 0.0)
        self._scan_warned = False
        # 最新一帧深度图（HxW float32，单位米）及其到达时刻。
        # 只存一帧：跟随要的是"现在"的深度，历史帧毫无用处，
        # 存队列只会让内存和延迟一起涨
        self.depth_img = None
        self.depth_stamp = 0.0
        # 原始像素单位 -> 米 的换算系数（16UC1 = depth_units，32FC1 = 1.0）
        self.depth_scale = 1.0
        # 深度图解析失败的告警只打一次（10Hz 失败会直接把日志洗掉）
        self._depth_parse_warned = False
        # 最近一次测距用的来源，'depth' / 'ground'，仅用于状态上报和调试
        self.source = '-'
        # 深度可用率统计（每秒打印一次），现场判断"深度到底工不工作"很快
        self._src_count = {'depth': 0, 'ground': 0}
        self._src_report_at = time.monotonic() + 10.0
        # 当前是否处于 follow 模式
        self.active = False
        self.state = 'idle'
        self.detail = '等模式切换'

        self.pub = self.create_publisher(
            Twist, self.get_parameter('cmd_vel_topic').value, 10)
        self.status_pub = self.create_publisher(
            TaskStatus, self.get_parameter('status_topic').value, 10)

        self.create_subscription(
            DetectionArray,
            self.get_parameter('detections_topic').value,
            self._on_detections, 10)
        self.create_subscription(
            CameraInfo, self.get_parameter('camera_info_topic').value,
            self._on_camera_info, 10)
        self.create_subscription(
            LaserScan, self.get_parameter('scan_topic').value,
            self._on_scan, 10)
        # 深度图 614KB/帧 @10Hz，用 BEST_EFFORT：
        #   1) 不要求 DDS 重传，丢一帧完全无所谓（下一帧 100ms 后到，
        #      人去哪了下一刻就知道了）；
        #   2) BEST_EFFORT 订阅者能匹配 RELIABLE 和 BEST_EFFORT 两种发布者，
        #      以后把驱动的 depth_qos 改成 sensor_data 也不会断。
        # 反过来（RELIABLE 订阅者）就只能匹配 RELIABLE 发布者。
        depth_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            Image, self.get_parameter('depth_topic').value,
            self._on_depth, depth_qos)
        self.create_subscription(
            String, self.get_parameter('mode_state_topic').value,
            self._on_mode, 10)

        self.create_timer(1.0 / self.control_rate, self._tick)
        self.create_timer(0.25, self._publish_status)

        self.get_logger().info(
            f'跟随节点已就绪：保持 {self.follow_distance:.2f}m，'
            f'相机高 {self.camera_height:.3f}m，'
            f'测距 = {"深度优先+单目兼底" if self.use_depth else "仅单目地面法"}，'
            f'输出 -> {self.get_parameter("cmd_vel_topic").value}；'
            f'等待模式切到 follow')

    # ---------- 输入回调 ----------

    def _on_mode(self, msg):
        mode = str(msg.data).strip().lower()
        was_active = self.active
        self.active = (mode == 'follow')
        if self.active != was_active:
            self.get_logger().info(
                '跟随已启用' if self.active else f'跟随已停用（模式={mode}）')
            # 启用时清掉旧目标：上次跟的人早走了，别把 3 秒前的坐标当真
            if self.active:
                self.target = None
                self.target_raw = None
                self._prev_u = None

    def _on_camera_info(self, msg):
        if msg.fx <= 0.0 or msg.fy <= 0.0:
            # 有些驱动在开流初期会发一条全 0 的 camera_info
            return
        new = (msg.fx, msg.fy, msg.cx, msg.cy)
        if self.intr != new:
            self.intr = new
            self.get_logger().info(
                f'相机内参已获取: fx={msg.fx:.1f} fy={msg.fy:.1f} '
                f'cx={msg.cx:.1f} cy={msg.cy:.1f} '
                f'({msg.width}x{msg.height})')

    def _on_scan(self, msg):
        inc = msg.angle_increment
        if inc <= 0.0 or not msg.ranges:
            return
        # 前向 ±safety_arc 的索引区间。角度换算不 clamp 到 [0, n)，
        # 因为雷达正前方（0 弧度）未必是数组第一个元素
        i0 = int(math.floor((-self.safety_arc - msg.angle_min) / inc))
        i1 = int(math.ceil((self.safety_arc - msg.angle_min) / inc))
        i0 = max(0, i0)
        i1 = min(len(msg.ranges) - 1, i1)
        if i1 < i0:
            return
        limit = min(self.max_scan_range, msg.range_max
                    if msg.range_max > 0 else self.max_scan_range)
        best = None
        for r in msg.ranges[i0:i1 + 1]:
            if not math.isfinite(r) or r <= 0.0 or r > limit:
                continue            # inf / 0 / 超量程 都是"这里没东西"
            if best is None or r < best:
                best = r
        # best 为 None 表示扇形内全是 inf = 前方空旷，这是正常情况，
        # 不能当成"没有数据"，所以存 None 表示"无遮挡"而不是"无效"
        self._scan = (best, time.monotonic())

    def _on_depth(self, msg):
        """缓存最新一帧深度图。

        为什么不订 /camera/depth/points：那个话题 307200 个点、50~100MB/s，
        而本节点只需要框内几十个像素的深度值。深度图（16UC1）是 614KB/帧、
        6MB/s，而且点云本来就是驱动从深度图逐点转换出来的 —— 直接用上游
        数据既省带宽又少一道转换。
        """
        if not self.use_depth:
            return
        try:
            if msg.encoding in ('16UC1', 'mono16'):
                itemsize = 2
            elif msg.encoding == '32FC1':
                itemsize = 4
            else:
                # 其他编码（如 16UC1;compressed）不处理，宁可不工作也不能乱算
                return
            if msg.step != msg.width * itemsize:
                # 行字节数不等于 w*itemsize 说明有 padding，reshape 会错位。
                # 本驱动不会出现，但错了要静默跳过而不是算出错距离
                return
            if msg.encoding == '32FC1':
                # 零拷贝视图：np.frombuffer 会持有 msg.data 的引用，
                # 不需要额外分配一张 1.2MB 的 float32 全图
                self.depth_img = np.frombuffer(msg.data, dtype=np.float32).reshape(
                    msg.height, msg.width)
                self.depth_scale = 1.0
            else:
                self.depth_img = np.frombuffer(msg.data, dtype=np.uint16).reshape(
                    msg.height, msg.width)
                # 不在这里转 float32：整图 307200 个 float32 = 1.2MB 分配，
                # 10Hz 下纯属浪费。换算推迟到 _depth_z 里只对 ROI 做
                self.depth_scale = self.depth_units
        except (ValueError, TypeError) as exc:
            # 数据长度和尺寸对不上：只警告一次，避免 10Hz 刷屏
            if not self._depth_parse_warned:
                self._depth_parse_warned = True
                self.get_logger().warn(
                    f'深度图解析失败（encoding={msg.encoding}, '
                    f'{msg.width}x{msg.height}, step={msg.step}）：{exc}')
            return
        if self.depth_stamp == 0.0:
            self.get_logger().info(
                f'深度图已就绪：{msg.encoding} {msg.width}x{msg.height}')
        self.depth_stamp = time.monotonic()

    def _on_detections(self, msg):
        if self.intr is None:
            return
        persons = [d for d in msg.detections
                   if str(d.class_name).strip().lower() == self.target_class
                   and d.confidence >= self.min_confidence]
        if not persons:
            # 不在这儿清空目标：单帧漏检很常见（人转身、被椅子挡一下），
            # 让 _tick 用 lost_timeout 判断，能容忍短暂丢帧
            return
        best = self._pick(persons)
        proj = self._project(best)
        if proj is None:
            return
        dist, bearing, source = proj
        self.source = source
        self._src_count[source] = self._src_count.get(source, 0) + 1
        now = time.monotonic()
        self.target_raw = (dist, bearing, now)
        if self.target is None:
            self.target = (dist, bearing, now)
        else:
            d_prev, a_prev, _ = self.target
            k = self.ema_alpha
            self.target = (d_prev + k * (dist - d_prev),
                           a_prev + k * (bearing - a_prev),
                           now)

    # ---------- 目标选择与测距 ----------

    def _pick(self, persons):
        """在多个 person 里挑一个主目标。

        打分 = 置信度 × 居中程度，再加"与上一帧横坐标接近"的连续性奖励。
        连续性奖励是为了多人在场（教室里很常见）时不来回跳 —— 一旦跳了，
        车会突然转向另一个人，比跟丢还危险。
        """
        _, _, cx, _ = self.intr
        best = None
        best_score = -1e9
        for det in persons:
            u = 0.5 * (det.x_min + det.x_max)
            center = 1.0 - min(1.0, abs(u - cx) / max(cx, 1.0))
            score = det.confidence * (0.5 + 0.5 * center)
            if self._prev_u is not None:
                # 横坐标差小于画面 1/4 宽 -> 认为还是同一个人
                if abs(u - self._prev_u) < 0.25 * max(cx, 1.0):
                    score += 0.25
            if score > best_score:
                best = det
                best_score = score
        if best is not None:
            self._prev_u = 0.5 * (best.x_min + best.x_max)
        return best

    def _project(self, det):
        """检测框 -> (斜距 m, 方位 rad, 来源)。两条路都不可用返回 None。

        深度优先，单目兼底。两者覆盖区间互补：
          深度  0.6~4m 准（Astra Pro Plus 物理极限），0.6m 内丢点
          单目  0.35~2.5m 准（靠脚点），3m 外误差爆炸
        人走紧跟到半米、走远到三米，两种场景都不会同时掉链子。
        """
        if self.intr is None:
            return None
        fx, fy, cx, cy = self.intr
        u = 0.5 * (det.x_min + det.x_max)
        x_n = (u - cx) / fx
        bearing = math.atan(x_n)

        # ---- 主路：深度图 ----
        z = self._depth_z(det)
        if z is not None:
            dist = z * math.hypot(x_n, 1.0)
            if self.min_distance <= dist <= self.max_distance:
                return dist, bearing, 'depth'
            # 深度值超出合理范围（多半是框里掺了背景）-> 交给单目再看一眼

        # ---- 备路：单目 + 地面约束 ----
        v = det.y_max                      # 底边 = 脚踩地面的位置
        v_n = (v - cy) / fy
        # v_n <= 0 表示脚在光轴之上 = 地上的人不可能在那儿，多半是误检，
        # 或者人太远、脚已经被画面下边界之外（那就该让距离上限去管）
        if v_n <= 1e-3:
            return None
        depth = self.camera_height / v_n
        if depth > self.max_scan_range:
            # 距离大到没有意义（人已在 8m 外），直接丢，别让后续数学溢出
            return None
        dist = depth * math.hypot(x_n, 1.0) * self.distance_scale
        if not (self.min_distance <= dist <= self.max_distance):
            return None
        return dist, bearing, 'ground'

    def _depth_z(self, det):
        """检测框下半部 ROI 的深度（沿光轴距离，米）。不可用返回 None。

        ROI 只取框的下 55%（depth_roi_top_ratio=0.45 以上）：
          框的上半部是头、肩膀、以及头顶后面的墙/走廊尽头，
          那些东西比人远得多，会把统计量拉大。
        人腿细、深色裤子反光弱，有效点可能很少 —— 所以用近端分位数而不是
        中位数，并且用 min_points 把"几乎没有有效点"的帧判死，
        宁可退回单目，也不拿噪声当距离。
        """
        if not self.use_depth or self.depth_img is None:
            return None
        if time.monotonic() - self.depth_stamp > self.depth_timeout:
            return None
        img = self.depth_img
        h, w = img.shape

        v0 = det.y_min + self.depth_roi_top * (det.y_max - det.y_min)
        u0 = int(round(det.x_min))
        u1 = int(round(det.x_max))
        v0 = int(round(v0))
        v1 = int(round(det.y_max))
        u0 = max(0, min(w - 1, u0))
        u1 = max(0, min(w - 1, u1))
        v0 = max(0, min(h - 1, v0))
        v1 = max(0, min(h - 1, v1))
        if u1 <= u0 or v1 <= v0:
            return None

        # 隔行隔列抽样：ROI 可能几千个点，跟随 10Hz 没必要全算，
        # 抽样对分位数几乎没影响，但 numpy 切片开销降一半。
        # 阈值先按原始像素单位算，避免对整张 ROI 做一次 float 转换
        roi = img[v0:v1 + 1:2, u0:u1 + 1:2].astype(np.float32)
        roi *= self.depth_scale
        valid = roi[(roi >= self.depth_min) & (roi <= self.depth_max)]
        if valid.size < self.depth_min_points:
            return None
        return float(np.percentile(valid, self.depth_percentile))

    # ---------- 控制 ----------

    def _control(self, dist, bearing):
        """距离 + 方位 -> (v, w, 阶段名)。"""
        err_d = dist - self.follow_distance
        err_a = bearing

        if (abs(err_d) <= self.distance_deadband
                and abs(err_a) <= self.angle_deadband):
            return 0.0, 0.0, 'hold'

        w = _clamp(self.k_angular * err_a, -self.max_angular,
                   self.max_angular)

        if abs(err_a) > self.turn_first_angle:
            # 人已经跑到侧面，先原地转过来。此时若还往前冲，会画大圈
            return 0.0, w, 'turn'

        # 只前进不后退：err_d < 0（人贴得太近）时 v 保持 0，等他自己走开。
        # 倒车需要后向传感器，本车没有，不冒这个险
        v = _clamp(self.k_linear * err_d, 0.0, self.max_linear)
        if v > 0.0:
            # 转弯越多前进越慢：横着走会撞到两侧障碍，也跟丢得快
            v *= max(0.0, 1.0 - abs(err_a) / self.angle_slow)
        return v, w, ('approach' if v > 0.0 else 'hold')

    def _scan_fresh(self):
        """返回 (前方最小距离 or None=无遮挡, 是否新鲜)。"""
        dist, stamp = self._scan
        age = time.monotonic() - stamp
        return dist, (stamp > 0.0 and age <= self.scan_timeout)

    def _tick(self):
        twist = Twist()
        if not self.active:
            if self.state != 'idle':
                self._set_state('idle', '模式不是 follow')
                # 只会执行一次（下次进来 state 已经是 idle），一次刹车足够
                self.pub.publish(twist)
            return

        if self.intr is None:
            self._set_state('no_camera',
                            '等 /camera/color/camera_info（相机没起？）')
            self.pub.publish(twist)
            return

        now = time.monotonic()
        if self.target is None:
            self._set_state('searching', '还没看到人')
            self.pub.publish(twist)
            return

        dist, bearing, stamp = self.target
        age = now - stamp
        if age > self.lost_timeout:
            # 目标丢失：先停；丢久了才慢慢转着找（有 search_rotate 才转）
            phase = 'target_lost'
            if self.search_rotate and age > self.search_timeout:
                twist.angular.z = self.search_angular
                phase = 'searching'
            self._set_state(phase, f'已丢失 {age:.1f}s')
            self.pub.publish(twist)
            return

        if not (self.min_distance <= dist <= self.max_distance):
            self._set_state('rejected',
                            f'测距 {dist:.2f}m 超范围，丢弃')
            self.pub.publish(twist)
            return

        v, w, phase = self._control(dist, bearing)

        # ---- 前向安全：人贴在车头时，PID 想往前但它其实挡着路 ----
        front, fresh = self._scan_fresh()
        if not fresh and not self._scan_warned:
            self._scan_warned = True
            self.get_logger().warn(
                f'激光超过 {self.scan_timeout:.1f}s 未更新，'
                f'限速到 {self.no_scan_ratio:.0%}（跟随仍可用，但没避障保护）')
        elif fresh and self._scan_warned:
            self._scan_warned = False
            self.get_logger().info('激光已恢复，解除限速')
        if not fresh:
            v = min(v, self.max_linear * self.no_scan_ratio)
            phase += '+no_scan'
        elif front is not None and front < self.safety_stop and v > 0.0:
            v = 0.0
            phase = 'blocked'

        twist.linear.x = v
        twist.angular.z = w
        self.pub.publish(twist)

        self.detail = (f'd={dist:.2f}m({self.source}) b={bearing:+.2f}rad '
                       f'v={v:.2f} w={w:+.2f}')
        if phase.startswith('approach') or phase == 'hold':
            state = 'following'
        elif phase == 'turn':
            state = 'turning'
        elif phase.startswith('blocked'):
            state = 'blocked'
        else:
            state = phase
        self._set_state(state, self.detail)

    # ---------- 状态上报 ----------

    def _set_state(self, state, detail):
        """状态变化时立刻发一条，便于外部（教学用的监控面板）及时看到。"""
        self.detail = detail
        if state == self.state:
            return
        prev = self.state
        self.state = state
        self.get_logger().info(f'跟随状态 {prev} -> {state}（{detail}）')
        self._publish_status()

    def _publish_status(self):
        msg = TaskStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'follow'
        msg.state = self.state
        msg.progress = 0.0
        msg.message = self.detail
        self.status_pub.publish(msg)

        # 每 30s 报一次测距来源构成。现场最常问的两个问题：
        #   "深度到底工作没？" -> 看 depth 占比
        #   "为什么距离总跳？" -> 若 ground 占比高，说明深度大面积不可用，
        #                         而单目在远处本来就不准
        now = time.monotonic()
        if now < self._src_report_at:
            return
        self._src_report_at = now + 30.0
        total = sum(self._src_count.values())
        if total == 0:
            return
        d = self._src_count.get('depth', 0)
        g = self._src_count.get('ground', 0)
        self.get_logger().info(
            f'测距来源统计（近 30s）：深度 {d} 帧 / 单目 {g} 帧'
            f'（共 {total} 帧，深度占比 {100.0 * d / total:.0f}%）')
        self._src_count = {'depth': 0, 'ground': 0}


def main(args=None):
    rclpy.init(args=args)
    node = FollowPerson()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # 退出前必须发一帧 0：mode_manager 的 source_timeout 只有 0.4s，
        # 靠它兜底也行，但显式刹车能让车在原地停稳而不是滑一小段
        try:
            node.pub.publish(Twist())
        except Exception:                      # noqa: BLE001
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
