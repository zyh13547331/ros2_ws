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
    底边就是脚踩地面的位置，配合相机高度（0.135m）和水平光轴就能反算：

        v_n = (y_bottom - cy) / fy      # 脚的像素在光轴下方多少个焦距
        dist = camera_height / v_n * hypot(x_n, 1)

    单目在 0.35~2.5m 准，3m 外脚点贴近画面中线、误差爆炸；
    深度在 0.6~4m 准，0.6m 内失效。两者覆盖区间正好互补。

实测来源可以在状态里看到：`d=1.02m(depth)` / `d=0.48m(ground)`。
单目分支的标定系数是 distance_scale；相机已装到左右中线（y=0），
居中安装下这两个系数应保持 1.0 / 0，只有装配误差或镜头系统误差才需重标。

控制
----
两种模式，由 use_nav2 选择：

  use_nav2=true（旧行为）
      把检测到的人脚点变换到 map 坐标系，在人和机器人之间生成保持距离的
      导航目标，实际速度由 Nav2 规划并经 velocity_smoother 输出。
      依赖 /map、map->base_footprint 定位和全局代价地图。

  use_nav2=false（默认，局部跟随）
      不需要地图也不需要定位：直接用「深度距离 + 方位角 + 前向激光」
      做 P 控，输出到 cmd_vel_follow，由 mode_manager 仲裁转发。
      适合“跟着人走”这种只需要局部信息的场景。

安全
----
  * 正前方与「转向方向」两个 ±safety_arc 扇区内过近 -> 停车
  * 深度图非地面点（椅子/桌腿/鞋）过近 -> 停车/减速（补雷达平面的盲区）
  * 雷达数据超时 -> 停车
  * 检测中断超过 detection_timeout -> 立即停车，不等 lost_timeout
  * 加速度限幅，避免履带打滑和 EKF 轮速跳变
  * Nav2 模式下额外由局部代价地图融合 /scan 与 /semantic_obstacles 绕障

Nav2 模式的目标通过 /navigate_to_pose 发送；局部模式直接发 cmd_vel_follow，
最终都由 mode_manager 转发到 cmd_vel_mux。
"""

import math
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from action_msgs.msg import GoalStatus
from cerberus_msgs.msg import DetectionArray, TaskStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def _clamp(value, low, high):
    """把 value 夹到 [low, high]。"""
    return max(low, min(high, value))


class FollowPerson(Node):
    """跟随主目标（person）保持固定距离。"""

    def __init__(self):
        super().__init__('follow_person')

        # ---- 话题 ----
        self.declare_parameter('detections_topic', '/cerberus/detections')
        # ByteTrack（cerberus_vision/byte_tracker_node）的输出：同一份检测，
        # 多了 track_id。有它就用它——多人交叉时靠 ID 锁定目标，
        # 比下面 _pick 里「横坐标接近」的连续性奖励可靠得多。
        self.declare_parameter('tracks_topic', '/cerberus/tracks')
        # 跟踪结果超过这么久没更新就退回无 ID 的原始检测
        self.declare_parameter('tracks_timeout', 0.8)
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        # 深度图（16UC1 或 32FC1）。bringup 里 depth_registration:=true，
        # 所以它已配准到彩色光学系，像素坐标和彩色图一一对应，
        # 检测框的 x_min/x_max/y_min/y_max 可以直接拿来裁 ROI。
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('mode_state_topic', '/cerberus/mode/state')
        # mode_manager 切模式时广播的撤销通知（std_msgs/String，内容为原因）。
        # 本节点自己持有 Nav2 goal handle，必须由自己 cancel。
        self.declare_parameter('nav_cancel_topic', '/cerberus/nav/cancel')
        self.declare_parameter('status_topic', '/cerberus/task/status')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')

        # ---- 目标识别 ----
        # 只跟人。COCO 里 person 的 class_name 就是 'person'
        self.declare_parameter('target_class', 'person')
        self.declare_parameter('min_confidence', 0.45)
        # 目标框左右抖动的平滑系数：越小越稳、越大越跟手。
        # 20Hz 下 0.35 约等于 100ms 时间常数，走路的腿部摆动正好被滤掉
        self.declare_parameter('ema_alpha', 0.35)

        # ---- 几何标定 ----
        self.declare_parameter('follow_distance', 1.00)   # 期望保持 m
        self.declare_parameter('distance_deadband', 0.05)  # m，仅抑制抖动
        # 相机离地高度 m，与 URDF 的 camera_z 保持一致
        self.declare_parameter('camera_height', 0.135)
        # 现场标定系数：读数偏小就调大。1.0 = 不修正
        self.declare_parameter('distance_scale', 1.0)
        # 相机安装偏角（rad）。相机光轴没对准车头时，车会斜着对人：
        # 实际偏右就填正，偏左填负。直行不转向时 b 的稳态读数即为偏差
        self.declare_parameter('bearing_offset', 0.0)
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

        # ---- Nav2 跟随目标 ----
        self.declare_parameter('navigate_to_pose_action', '/navigate_to_pose')
        self.declare_parameter('goal_update_distance', 0.40)
        self.declare_parameter('goal_update_interval', 1.0)
        self.declare_parameter('goal_retry_interval', 2.0)
        self.declare_parameter('control_rate', 20.0)

        # ---- 局部跟随（不依赖全局地图）----
        # true  = 交给 Nav2：需要 /map、定位 TF（map->base_footprint）和全局代价地图
        # false = 只用局部信息（深度测距 + 前向激光）直接输出速度，
        #         不需要地图、不需要定位，车相对那个人的位置就能跟。
        self.declare_parameter('use_nav2', True)
        # 局部模式的输出去向；mode_manager 的 source_follow 必须指到这个话题
        self.declare_parameter('cmd_vel_topic', 'cmd_vel_follow')
        self.declare_parameter('max_linear', 0.50)
        self.declare_parameter('max_angular', 0.80)
        self.declare_parameter('linear_gain', 0.8)
        self.declare_parameter('angular_gain', 1.5)
        # 方位死区：车头正对时不要来回抖
        self.declare_parameter('angular_deadband', 0.05)
        # 方位差大于此角先原地转向，不边走边转（避免贴着人斜冲）
        self.declare_parameter('turn_in_place_angle', 0.60)
        # 前向激光余量小于该值时按比例减速；0 = 不减速
        self.declare_parameter('slow_margin', 0.50)
        # Nav2 模式下目标点至少前移这么多。必须大于 goal checker 的
        # xy_goal_tolerance(0.15~0.25m)，否则目标点会被判"已到达"而不发速度
        self.declare_parameter('goal_min_advance', 0.45)

        # ---- 障碍防护（局部模式）----
        # 激光只能看到一个平面（雷达离地 19cm），椅子/桌腿/鞋这类在平面以上的
        # 东西只能靠深度图补。判据：同一像素行上地面理论距离是
        # camera_height/sin(θ)，实测明显小于它 = 站着高于地面的东西。
        self.declare_parameter('obstacle_check', True)
        self.declare_parameter('obstacle_stride', 4)        # 深度图抽样步长
        self.declare_parameter('obstacle_stop', 0.45)        # m，小于此停车
        self.declare_parameter('obstacle_slow', 0.90)        # m，小于此减速
        # 实测深度 < 地面理论距离×此比例 才判为非地面；太大容易把地面起伏
        # 当障碍，太小会漏掉矮物体
        self.declare_parameter('obstacle_ground_ratio', 0.75)
        # 比地面理论距离还要再近这么多米才算障碍。单靠比例在近处（地面
        # 距离 0.6~0.9m 的那几行）会被深度噪声误报。
        self.declare_parameter('obstacle_margin', 0.25)
        self.declare_parameter('obstacle_min_points', 8)
        # 障碍检测重算间隔（秒）。深度图 10Hz 更新，20Hz 控制环
        # 没必要每帧都重算 ROI
        self.declare_parameter('obstacle_interval', 0.10)
        # 剔除目标框左右各这么多列（像素），避免把跟随对象的腿当障碍
        self.declare_parameter('obstacle_box_margin_px', 24)

        # ---- 检测中断 ----
        # 检测一断就停车。lost_timeout(2s) 太长：0.15m/s 下能盲走 0.3m。
        # 这里只负责停车，2s 的 lost_timeout 只用来决定状态字是否算丢失。
        self.declare_parameter('detection_timeout', 0.5)
        # 检测年龄进入 (uncertain_timeout, detection_timeout] 时降速保持朝向：
        # 还没到停车门限，但已经不是“确认识别”，不能全速盲冲。
        self.declare_parameter('uncertain_timeout', 0.25)
        self.declare_parameter('uncertain_speed_scale', 0.5)
        # blocked 持续超过该时长升级为 safe_stop（停车持续监测，自动恢复）。
        self.declare_parameter('safe_stop_hold', 2.0)
        # 单目地面测距的可信度低于深度，按这个系数降速（不覆盖深度结果）。
        self.declare_parameter('ground_speed_scale', 0.7)

        # ---- 速度爬升曲线 ----
        # 距离在 [speed_ramp_min, speed_ramp_max] 之间时速度从 0 线性升到
        # max_linear；更近就停，更远就恒为 max_linear。
        # 人走得慢时靠近就自动减速，不会一贴一停。
        self.declare_parameter('speed_ramp_min', 0.50)   # m，此距离速度为 0
        self.declare_parameter('speed_ramp_max', 1.00)   # m，此距离达到上限
        # Nav2 模式下本节点不直接规划，而是把 Nav2 输出的速度按距离限幅后
        # 转发到 cmd_vel_topic：Nav2 负责绕障，速度曲线仍在视觉侧。
        self.declare_parameter('nav_cmd_vel_topic', 'cmd_vel')
        # Nav2 速度流超过这个时间没更新就发 0，避免用旧速度盲走
        self.declare_parameter('nav_cmd_timeout', 0.30)

        # ---- 丢目标后的搜索旋转 ----
        # 超过 lost_timeout 仍没看到人，就原地慢慢转一圈找人；
        # 转满 search_duration 秒或周围不够空就停下。
        self.declare_parameter('search_enabled', True)
        self.declare_parameter('search_angular', 0.35)     # rad/s
        self.declare_parameter('search_duration', 20.0)    # s，约一圈多
        self.declare_parameter('search_direction', 1.0)    # 正=左转
        self.declare_parameter('search_clearance', 0.25)   # m，须 >0.192 且 <safety_stop
        # 按「人最后消失的方向」决定往哪边找，而不是永远朝同一个固定方向转。
        # 原来的 search_direction 是写死的常量：人往右走出画面，车却固定左转，
        # 只会越找越远，20s 预算基本白烧。相机水平半 FOV 只有 30.6°
        # （fx=542.8, cx=320.4），人在 1.2m 处横向可见半宽仅 0.71m，
        # 1.2m/s 侧向走动时 0.6s 就出画，方向信息是唯一可靠的线索。
        # 关掉则退回旧的固定方向行为。
        self.declare_parameter('search_follow_bearing', True)
        # 丢失前最后几帧的方位角速度（rad/s）估计。人快速侧移时这一项用来
        # 把搜索转速提上去，否则按 search_angular 慢转追不上。
        self.declare_parameter('search_bearing_gain', 1.0)

        # ---- 底盘轮速饱和 ----
        # 底盘固件对左右轮【各自】夹到 ±wheel_limit，所以边前进边转向时
        # 快的那一侧会先顶到上限，实际角速度低于指令值且无人知晓。
        # 见 _desaturate()。track_mm 必须与 chassis_driver 的 track_mm 一致
        # （默认 211），wheel_limit 对应 CHASSIS_MAX_WHEEL_MMPS(500)。
        self.declare_parameter('track_mm', 211.0)
        self.declare_parameter('wheel_limit_mmps', 500.0)

        # ---- 加速度限制 ----
        # 阶跃起步在履带上会打滑，轮速和 EKF 里程计也会跟着跳。
        # 停车不走这条路径：安全优先，立即归零。
        self.declare_parameter('max_accel', 0.5)             # m/s^2
        self.declare_parameter('max_decel', 1.0)             # m/s^2
        self.declare_parameter('max_angular_accel', 3.0)     # rad/s^2

        # ---- 安全 ----
        self.declare_parameter('safety_arc_deg', 25.0)
        self.declare_parameter('safety_stop', 0.35)     # m
        self.declare_parameter('max_scan_range', 8.0)    # m
        self.declare_parameter('scan_timeout', 1.0)      # s

        # ---- 目标丢失后的行为 ----
        self.declare_parameter('lost_timeout', 2.0)     # s，超过判丢失

        self.target_class = str(
            self.get_parameter('target_class').value).strip().lower()
        self.min_confidence = float(
            self.get_parameter('min_confidence').value)
        self.ema_alpha = float(self.get_parameter('ema_alpha').value)
        self.follow_distance = float(
            self.get_parameter('follow_distance').value)
        self.distance_deadband = float(
            self.get_parameter('distance_deadband').value)
        self.camera_height = float(
            self.get_parameter('camera_height').value)
        self.distance_scale = float(
            self.get_parameter('distance_scale').value)
        self.bearing_offset = float(
            self.get_parameter('bearing_offset').value)
        # 相机已改为左右中线安装；若参数里还留着旧偏置相机的补偿值，
        # 会把「本来就对称」的方位角再拉偏，必须提醒一次。
        if (abs(self.bearing_offset) > 0.02
                or abs(self.distance_scale - 1.0) > 0.2):
            self.get_logger().warn(
                f'单目标定值像旧偏置相机的补偿：'
                f'bearing_offset={self.bearing_offset:+.3f} rad、'
                f'distance_scale={self.distance_scale:.2f}。'
                '相机已居中（y=0）且离地 135mm；未重新标定就建议复位为 '
                '0 / 1.0，否则会引入系统性偏差。')
        self.min_distance = float(self.get_parameter('min_distance').value)
        self.max_distance = float(self.get_parameter('max_distance').value)
        self.global_frame = str(self.get_parameter('global_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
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
        self.goal_update_distance = float(
            self.get_parameter('goal_update_distance').value)
        self.goal_update_interval = float(
            self.get_parameter('goal_update_interval').value)
        self.goal_retry_interval = float(
            self.get_parameter('goal_retry_interval').value)
        self.navigate_to_pose_action = str(
            self.get_parameter('navigate_to_pose_action').value)
        self.control_rate = float(self.get_parameter('control_rate').value)
        self.use_nav2 = bool(self.get_parameter('use_nav2').value)
        self.max_linear = float(self.get_parameter('max_linear').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        self.linear_gain = float(self.get_parameter('linear_gain').value)
        self.angular_gain = float(self.get_parameter('angular_gain').value)
        self.angular_deadband = float(
            self.get_parameter('angular_deadband').value)
        self.turn_in_place_angle = float(
            self.get_parameter('turn_in_place_angle').value)
        self.slow_margin = float(self.get_parameter('slow_margin').value)
        self.goal_min_advance = float(
            self.get_parameter('goal_min_advance').value)
        self.obstacle_check = bool(
            self.get_parameter('obstacle_check').value)
        self.obstacle_stride = max(
            1, int(self.get_parameter('obstacle_stride').value))
        self.obstacle_stop = float(
            self.get_parameter('obstacle_stop').value)
        self.obstacle_slow = float(
            self.get_parameter('obstacle_slow').value)
        self.obstacle_ground_ratio = float(
            self.get_parameter('obstacle_ground_ratio').value)
        self.obstacle_margin = float(
            self.get_parameter('obstacle_margin').value)
        self.obstacle_min_points = int(
            self.get_parameter('obstacle_min_points').value)
        self.obstacle_interval = float(
            self.get_parameter('obstacle_interval').value)
        self.obstacle_box_margin_px = float(
            self.get_parameter('obstacle_box_margin_px').value)
        self.detection_timeout = float(
            self.get_parameter('detection_timeout').value)
        self.uncertain_timeout = float(
            self.get_parameter('uncertain_timeout').value)
        self.uncertain_speed_scale = float(
            self.get_parameter('uncertain_speed_scale').value)
        self.safe_stop_hold = float(
            self.get_parameter('safe_stop_hold').value)
        # 一轮搜索旋转走完后，冷却多久自动开始下一轮；0 = 不自动重试
        self.declare_parameter('search_restart_delay', 5.0)
        self.search_restart_delay = float(
            self.get_parameter('search_restart_delay').value)
        self.ground_speed_scale = float(
            self.get_parameter('ground_speed_scale').value)
        self.speed_ramp_min = float(
            self.get_parameter('speed_ramp_min').value)
        self.speed_ramp_max = float(
            self.get_parameter('speed_ramp_max').value)
        self.nav_cmd_timeout = float(
            self.get_parameter('nav_cmd_timeout').value)
        self.search_enabled = bool(
            self.get_parameter('search_enabled').value)
        self.search_angular = float(
            self.get_parameter('search_angular').value)
        self.search_duration = float(
            self.get_parameter('search_duration').value)
        self.search_direction = 1.0 if float(
            self.get_parameter('search_direction').value) >= 0.0 else -1.0
        self.search_clearance = float(
            self.get_parameter('search_clearance').value)
        self.search_follow_bearing = bool(
            self.get_parameter('search_follow_bearing').value)
        self.search_bearing_gain = float(
            self.get_parameter('search_bearing_gain').value)
        self.track_mm = float(self.get_parameter('track_mm').value)
        self.wheel_limit = float(
            self.get_parameter('wheel_limit_mmps').value)
        self.max_accel = float(self.get_parameter('max_accel').value)
        self.max_decel = float(self.get_parameter('max_decel').value)
        self.max_angular_accel = float(
            self.get_parameter('max_angular_accel').value)
        self.safety_arc = math.radians(
            float(self.get_parameter('safety_arc_deg').value))
        self.safety_stop = float(self.get_parameter('safety_stop').value)
        self.max_scan_range = float(
            self.get_parameter('max_scan_range').value)
        self.scan_timeout = float(self.get_parameter('scan_timeout').value)
        self.lost_timeout = float(self.get_parameter('lost_timeout').value)

        # ---- 运行时状态 ----
        # 相机内参 (fx, fy, cx, cy)，拿到 camera_info 之前不做任何测距
        self.intr = None
        self.camera_frame = ''
        # (距离, 方位, map_x, map_y, 单调时刻)；None = 还没见过有效目标
        self.target = None
        # 原始（未平滑）值，只用于日志对照
        self.target_raw = None
        # 上一帧选中目标的横向像素中心，用于多人在场时锁定同一个人
        self._prev_u = None
        # ByteTrack 锁定的目标 ID（0 = 还没锁定/跟踪节点没起）
        self._locked_track_id = 0
        # 最近一次收到 /cerberus/tracks 的时刻，用于判断能否信任带 ID 的检测
        self._tracks_stamp = float('-inf')
        # 最近一帧雷达：整帧距离 + 对应角度表。只存前向最小值不够用——
        # 人偏到侧前方时要查「转向后」那个方向的障碍。
        self._scan_ranges = None
        self._scan_angles = None
        self._scan_cos = None
        self._scan_sin = None
        self._scan_range_max = 0.0
        self._scan_stamp = 0.0
        # 非地面障碍检测的缓存：深度图 10Hz 才更新，控制环 20Hz，
        # 没必要每个周期都重算一遍
        self._obstacle_at = 0.0
        self._obstacle_value = None
        # blocked 首次触发的单调时刻；持续过久升级为 safe_stop
        self._blocked_since = None
        self._scan_warned = False
        # 最近一帧选中的目标框，用于剔除非地面障碍检测里的“人腿”
        self._last_det = None
        # 上一次实际输出的速度，用于加速度限制
        self._last_v = 0.0
        self._last_w = 0.0
        self._last_cmd_at = 0.0
        # 搜索旋转的起始时刻；None = 当前不在搜索
        self._search_started = None
        # 已累计的有效旋转时长（被障碍挡住/雷达过期时不计入，
        # 否则人刚走开挡几秒就把 20s 预算耗光，之后再也不转）
        self._search_elapsed = 0.0
        self._search_last = None
        # 丢失瞬间的方位线索：(bearing, 单调时刻)。这是「人往哪边走了」的
        # 唯一可靠信息 —— 丢失后视野里什么都没有，只剩它和里程计。
        self._last_bearing = None
        self._last_bearing_at = 0.0
        # 由最近两次 bearing 差分估计的角速度（rad/s，正=人相对车在往左偏）
        self._bearing_rate = 0.0
        # 本次搜索实际使用的方向（+1 左 / -1 右），仅用于日志与状态上报
        self._search_dir_used = 0.0
        # 最近一帧 Nav2 速度 (v, w, 单调时刻)，用于按距离限幅后转发
        self._nav_cmd = (0.0, 0.0, 0.0)
        self._tf_warned = False
        # 检测 stamp 超前于 TF 缓冲区、退化为"取最新变换"的累计次数
        self._future_clamp_count = 0
        self._target_transform_error = ''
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
        self._goal_client = ActionClient(
            self, NavigateToPose, self.navigate_to_pose_action)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._goal_handle = None
        self._goal_response_future = None
        self._goal_result_future = None
        self._desired_goal = None
        self._sent_goal_xy = None
        self._goal_request_xy = None
        self._goal_request_at = float('-inf')
        self._goal_sent_at = float('-inf')
        self._canceling = False
        self._cancel_on_accept = False
        # 当前是否处于 follow 模式
        self.active = False
        self.state = 'idle'
        self.detail = '等模式切换'

        self.status_pub = self.create_publisher(
            TaskStatus, self.get_parameter('status_topic').value, 10)
        # 局部跟随的速度出口。mode_manager 的 source_follow 要指到这里，
        # 否则仲裁器拿不到速度，车会一动不动。
        self._cmd_pub = self.create_publisher(
            Twist, self.get_parameter('cmd_vel_topic').value, 10)

        self.create_subscription(
            DetectionArray,
            self.get_parameter('detections_topic').value,
            self._on_detections, 10)
        self.create_subscription(
            DetectionArray,
            self.get_parameter('tracks_topic').value,
            self._on_tracks, 10)
        self.create_subscription(
            CameraInfo, self.get_parameter('camera_info_topic').value,
            self._on_camera_info, 10)
        # ydlidar 用 SensorDataQoS 发布 /scan；保持 BEST_EFFORT 才能兼容。
        # rclpy 里对应的预设叫 qos_profile_sensor_data（没有 SensorDataQoS，
        # 那是 rclcpp 的名字）。
        self.create_subscription(
            LaserScan, self.get_parameter('scan_topic').value,
            self._on_scan, qos_profile_sensor_data)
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
        self.create_subscription(
            String, self.get_parameter('nav_cancel_topic').value,
            self._on_nav_cancel, 10)
        # Nav2 模式下订阅平滑后的速度，按目标距离限幅后再转发
        if self.use_nav2:
            self.create_subscription(
                Twist, self.get_parameter('nav_cmd_vel_topic').value,
                self._on_nav_cmd, 10)

        self.create_timer(1.0 / self.control_rate, self._tick)
        self.create_timer(0.25, self._publish_status)

        mode_desc = (f'Nav2 action={self.navigate_to_pose_action}，'
                     f'目标坐标系={self.global_frame}' if self.use_nav2 else
                     f'局部跟随（不需要地图/定位），输出 '
                     f'{self._cmd_pub.topic_name}')
        self.get_logger().info(
            f'跟随节点已就绪：保持 {self.follow_distance:.2f}m，'
            f'{mode_desc}；等待模式切到 follow')

    # ---------- 输入回调 ----------

    def _on_mode(self, msg):
        mode = str(msg.data).strip().lower()
        was_active = self.active
        self.active = (mode == 'follow')
        if self.active != was_active:
            self.get_logger().info(
                '跟随已启用' if self.active else f'跟随已停用（模式={mode}）')
            if self.active:
                self.target = None
                self.target_raw = None
                self._prev_u = None
                self._locked_track_id = 0
                self._tracks_stamp = float('-inf')
                self._target_transform_error = ''
                self._search_started = None
                self._search_elapsed = 0.0
                self._search_last = None
            else:
                self._cancel_navigation()

    def _on_nav_cancel(self, msg):
        """上层要求撤销导航目标（模式切换、远程取消等）。

        mode_manager 只转发速度、不持有 action goal handle，无法自己 cancel；
        它广播撤销通知，由持有者撤销自己的目标，避免模式切走后
        Nav2 行为树继续执行旧目标。
        """
        reason = str(msg.data).strip() or '未说明原因'
        self.get_logger().info(f'收到导航撤销通知（{reason}），取消当前目标')
        self._cancel_navigation()
        self._blocked_since = None

    def _on_camera_info(self, msg):
        # ROS 2 的 CameraInfo 没有 fx/fy/cx/cy 属性，内参在 K 矩阵里：
        #   k[0]=fx  k[4]=fy  k[2]=cx  k[5]=cy
        # 注意 ROS 2 把 ROS 1 的 K/R/P 改成了小写 k/r/p，
        # 写成 msg.K 或 msg.fx 都会 AttributeError，而且是在第一帧
        # camera_info 到达时才炸，节点看起来“启动正常然后突然死掉”。
        k = msg.k
        fx, fy = k[0], k[4]
        cx, cy = k[2], k[5]
        if fx <= 0.0 or fy <= 0.0:
            # 有些驱动在开流初期会发一条全 0 的 camera_info
            return
        new = (fx, fy, cx, cy)
        self.camera_frame = str(msg.header.frame_id).strip()
        if self.intr != new:
            self.intr = new
            self.get_logger().info(
                f'相机内参已获取: fx={fx:.1f} fy={fy:.1f} '
                f'cx={cx:.1f} cy={cy:.1f} '
                f'({msg.width}x{msg.height}, frame={self.camera_frame})')

    def _on_scan(self, msg):
        # 非跟随模式不做三角函数预算：雷达 8.5Hz，每帧 np.arange+cos+sin
        # 是白烧。切回 follow 后下一帧就恢复，不影响判障新鲜度
        # （_scan_fresh 只在 active 分支里调用）。
        if not self.active:
            return
        inc = msg.angle_increment
        if inc <= 0.0 or not msg.ranges:
            return
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        angles = (msg.angle_min
                  + inc * np.arange(ranges.size, dtype=np.float32))
        self._scan_ranges = ranges
        self._scan_angles = angles
        # 预先算好 sin/cos：_scan_min 在 20Hz × 3 个窗口里反复查，
        # 每帧重算一次三角函数比每次都做 atan2 便宜一个数量级。
        self._scan_cos = np.cos(angles)
        self._scan_sin = np.sin(angles)
        self._scan_range_max = msg.range_max
        self._scan_stamp = time.monotonic()

    def _scan_min(self, center, half_angle):
        """任意角度窗口内的最近障碍距离；None = 窗口内空旷或数据无效。"""
        ranges = self._scan_ranges
        if ranges is None or self._scan_cos is None:
            return None
        # |angle-center| <= half 等价于 cos(angle-center) >= cos(half)
        # （half 在 [0, pi] 内），用点积即可，不需要逐元素 atan2，
        # 也自动处理 ±pi 接缝。
        cdelta = (self._scan_cos * math.cos(center)
                  + self._scan_sin * math.sin(center))
        seg = ranges[cdelta >= math.cos(half_angle)]
        if seg.size == 0:
            return None
        limit = min(self.max_scan_range,
                    self._scan_range_max if self._scan_range_max > 0.0
                    else self.max_scan_range)
        # inf / 0 / 超量程 都是"这里没东西"，不能当成障碍
        valid = seg[np.isfinite(seg) & (seg > 0.0) & (seg <= limit)]
        if valid.size == 0:
            return None
        return float(valid.min())

    def _on_depth(self, msg):
        """缓存最新一帧深度图。

        为什么不订 /camera/depth/points：那个话题 307200 个点、50~100MB/s，
        而本节点只需要框内几十个像素的深度值。深度图（16UC1）是 614KB/帧、
        6MB/s，而且点云本来就是驱动从深度图逐点转换出来的 —— 直接用上游
        数据既省带宽又少一道转换。
        """
        if not self.use_depth:
            return
        # 非跟随模式不缓存深度。深度是 640x480 16UC1、~614KB/帧@10Hz，
        # 光 rclpy 把 CDR 还原成 Image 就要拷 6MB/s；idle 时这份拷贝纯属浪费。
        # 切回 follow 后 0.1s 内就有新帧，depth_stamp 的时效判断会自然过滤旧数据。
        if not self.active:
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

    def _on_tracks(self, msg):
        """带 track_id 的检测优先：同一目标靠 ID 锁定，不靠位置推断。"""
        self._tracks_stamp = time.monotonic()
        self._on_detections(msg, from_tracks=True)

    def _on_detections(self, msg, from_tracks=False):
        if (not from_tracks
                and time.monotonic() - self._tracks_stamp
                <= float(self.get_parameter('tracks_timeout').value)):
            # 跟踪节点在跑，无 ID 的原始检测是重复信息，忽略它
            return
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
        # 记下这一帧的框，非地面障碍检测要用它剔除“跟随对象自己的腿”
        self._last_det = best
        proj = self._project(best)
        if proj is None:
            return
        if not self.camera_frame:
            self._target_transform_error = 'CameraInfo 缺少 frame_id'
            return
        dist, bearing, source, camera_point = proj
        map_x = 0.0
        map_y = 0.0
        if self.use_nav2:
            # 只有交给 Nav2 才需要 map 系坐标，也就才需要全局地图与定位。
            # 局部跟随的距离/方位在相机系里已经算完，不需要任何 map 变换。
            transform = self._lookup_camera_transform(msg.header.stamp)
            if transform is None:
                return
            map_x, map_y, _ = self._transform_point(
                camera_point, transform.transform)
            self._tf_warned = False
            self._target_transform_error = ''
        self.source = source
        self._src_count[source] = self._src_count.get(source, 0) + 1
        now = time.monotonic()
        # 记录方位线索。丢人之后视野里什么都没有，只剩这个能说明人往哪边走了。
        # 用（未平滑的）bearing 差分估角速度：人快速侧移时这个值能到 1 rad/s
        # 以上，正是搜索时该往那边快转的依据。
        if self._last_bearing is not None:
            dt = now - self._last_bearing_at
            if 0.02 < dt < 1.0:
                rate = (bearing - self._last_bearing) / dt
                # 一阶低通：单帧检测抖动（框跳几像素）不该被当成真实侧移
                self._bearing_rate += 0.4 * (rate - self._bearing_rate)
        self._last_bearing = bearing
        self._last_bearing_at = now
        self.target_raw = (dist, bearing, map_x, map_y, now)
        if self.target is None:
            self.target = self.target_raw
        else:
            d_prev, a_prev, x_prev, y_prev, _ = self.target
            k = self.ema_alpha
            self.target = (d_prev + k * (dist - d_prev),
                           a_prev + k * (bearing - a_prev),
                           x_prev + k * (map_x - x_prev),
                           y_prev + k * (map_y - y_prev),
                           now)
        # 重新看到人：结束搜索旋转，重置累计时长
        self._search_started = None
        self._search_elapsed = 0.0
        self._search_last = None

    # ---------- 目标选择与测距 ----------

    def _lookup_camera_transform(self, stamp_msg):
        """把相机系目标换算到 global_frame 所需的变换。

        为什么不直接 lookup_transform(global, camera, stamp)：
        检测消息的 header.stamp 是【图像采集时刻】，实测到达 follow_person 时
        已经滞后 190~290ms（MJPEG 解码 + NPU 推理 + 后处理 + DDS）。
        而 EKF 的 odom->base_footprint 是 20Hz（周期 50ms），实测相邻帧间隔
        p50=47ms、p99=102ms、最大 117ms。一旦"检测 stamp"晚于"TF 缓冲区里
        最新的时刻"，tf2 立刻抛 extrapolation into the future：

            Requested time 1793946001.951237
            but the latest data is at time 1793946001.833588   (差 118ms)

        原来那句 lookup 没给 timeout，失败就直接 return，等于这一帧目标整个
        丢掉 —— 表现出来就是跟随一顿一顿的。而差 118ms 本身在物理上无关紧要：
        这段时间车最多走 0.50m/s × 0.118s ≈ 5.9cm。

        策略：
          1. 先按精确 stamp 查（正常情况，最准）；
          2. 若属于"要查的时刻比最新数据还新"（外插），退到最新可用时刻；
          3. 其它错误（frame 不存在、链断了）不猜测，原样上报 —— 那种情况
             等到下一帧也一样是错的，掩盖它只会让问题更难查。
        """
        stamp = Time.from_msg(stamp_msg)
        try:
            return self._tf_buffer.lookup_transform(
                self.global_frame, self.camera_frame, stamp)
        except TransformException as exc:
            text = str(exc)
            # tf2 的外插异常文本，Humble 里两种情况都含 ExtrapolationException
            future = 'extrapolation into the future' in text.lower()
        if not future:
            self._target_transform_error = text
            if not self._tf_warned:
                self._tf_warned = True
                self.get_logger().warn(
                    f'无法将相机目标变换到 {self.global_frame}：{text}')
            return None

        # 外插：用最新可用时刻再查一次（Time() == 0，tf2 语义为"取最新"）
        try:
            transform = self._tf_buffer.lookup_transform(
                self.global_frame, self.camera_frame, Time())
        except TransformException as exc:
            self._target_transform_error = str(exc)
            if not self._tf_warned:
                self._tf_warned = True
                self.get_logger().warn(
                    f'无法将相机目标变换到 {self.global_frame}：{exc}')
            return None

        # 只提示一次：这是高频路径，10~20Hz 刷屏会把其它日志洗掉。
        # 转折点在于它不再丢帧 —— 所以没必要按"错误"反复报警。
        self._future_clamp_count += 1
        if self._future_clamp_count == 1:
            self.get_logger().info(
                '检测时间戳略超前于 TF（图像采集时刻 vs EKF 最新帧），'
                '已改用最新可用变换；这不影响跟随（差 <150ms ≈ 3cm）')
        return transform

    def _pick(self, persons):
        """在多个 person 里挑一个主目标。

        打分 = 置信度 × 居中程度，再加两类连续性奖励：
          - 有 track_id 时：**同一个 ID 直接加权**（最强、最可靠）；
          - 没有 track_id 时：与上一帧横坐标接近（退化的连续性判断）。
        多人交叉时位置判据会直接跳人，ID 判据不会——车突然转向另一个人，
        比跟丢还危险。
        """
        _, _, cx, _ = self.intr
        best = None
        best_score = -1e9
        for det in persons:
            u = 0.5 * (det.x_min + det.x_max)
            center = 1.0 - min(1.0, abs(u - cx) / max(cx, 1.0))
            score = det.confidence * (0.5 + 0.5 * center)
            track_id = int(getattr(det, 'track_id', 0) or 0)
            if track_id and track_id == self._locked_track_id:
                # 锁定有效：给一个远大于其他项的加成，只要这个 ID 还在视野里
                # 就不会被另一个更靠近画面中心的人抢走
                score += 1.0
            elif self._prev_u is not None:
                # 横坐标差小于画面 1/4 宽 -> 认为还是同一个人
                if abs(u - self._prev_u) < 0.25 * max(cx, 1.0):
                    score += 0.25
            if score > best_score:
                best = det
                best_score = score
        if best is not None:
            self._prev_u = 0.5 * (best.x_min + best.x_max)
            best_track = int(getattr(best, 'track_id', 0) or 0)
            if best_track:
                if best_track != self._locked_track_id:
                    self.get_logger().info(
                        f'跟随目标锁定为 track_id={best_track}'
                        f'（原 ID {self._locked_track_id}）')
                self._locked_track_id = best_track
            elif self._locked_track_id:
                # 本帧没有任何带 ID 的框（跟丢或跟踪节点没起），
                # 保持锁定不变，等 ID 回来
                pass
        return best

    def _project(self, det):
        """检测框 -> (斜距 m, 方位 rad, 来源, 相机系脚点 XYZ)。

        深度优先，单目兼底。两者覆盖区间互补：
          深度  0.6~4m 准（Astra Pro Plus 物理极限），0.6m 内丢点
          单目  0.35~2.5m 准（靠脚点），3m 外误差爆炸
        人走紧跟到半米、走远到三米，两种场景都不会同时掉链子。
        """
        if self.intr is None:
            return None
        fx, fy, cx, cy = self.intr
        u = 0.5 * (det.x_min + det.x_max)
        v_n = (det.y_max - cy) / fy
        x_n = (u - cx) / fx
        # 相机光学系 x 朝右：atan(x_n) 为正 = 目标在画面右侧。
        # 但 ROS 的 angular.z 正方向是逆时针（向左），雷达角也是“正 = 左”。
        # 这里统一成“正 = 左”，否则直接控速时转向会反：目标偏右反而左转，
        # 越转越偏，形成正反馈（表现为车一直往一侧画弧）。
        bearing = -math.atan(x_n) + self.bearing_offset

        # ---- 主路：深度图 ----
        z = self._depth_z(det)
        if z is not None:
            dist = z * math.hypot(x_n, 1.0)
            if self.min_distance <= dist <= self.max_distance:
                return dist, bearing, 'depth', (x_n * z, v_n * z, z)
            # 深度值超出合理范围（多半是框里掺了背景）-> 交给单目再看一眼

        # ---- 备路：单目 + 地面约束 ----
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
        return dist, bearing, 'ground', (x_n * depth, v_n * depth, depth)

    @staticmethod
    def _transform_point(point, transform):
        """Apply a geometry_msgs/Transform to a 3D point."""
        rotation = transform.rotation
        translation = transform.translation
        vector = (point[0], point[1], point[2])

        # q * v * q^-1, expanded to avoid an extra dependency on tf2_geometry_msgs.
        qx, qy, qz, qw = rotation.x, rotation.y, rotation.z, rotation.w
        tx = 2.0 * (qy * vector[2] - qz * vector[1])
        ty = 2.0 * (qz * vector[0] - qx * vector[2])
        tz = 2.0 * (qx * vector[1] - qy * vector[0])
        rotated = (
            vector[0] + qw * tx + qy * tz - qz * ty,
            vector[1] + qw * ty + qz * tx - qx * tz,
            vector[2] + qw * tz + qx * ty - qy * tx,
        )
        return (
            translation.x + rotated[0],
            translation.y + rotated[1],
            translation.z + rotated[2],
        )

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

    def _scan_fresh(self):
        """返回 (前方最小距离 or None=无遮挡, 是否新鲜)。"""
        age = time.monotonic() - self._scan_stamp
        fresh = self._scan_stamp > 0.0 and age <= self.scan_timeout
        return self._scan_min(0.0, self.safety_arc), fresh

    def _make_goal(self, robot_transform, target_x, target_y):
        """Return a map-frame goal that keeps the robot behind the person."""
        robot_x = robot_transform.translation.x
        robot_y = robot_transform.translation.y
        dx = target_x - robot_x
        dy = target_y - robot_y
        distance = math.hypot(dx, dy)
        # 超过期望跟随距离就该往前压，不再额外叠加死区：
        # 旧逻辑要 1.0+0.15=1.15m 才发目标，表现就是"看到人却不动"。
        if distance <= self.follow_distance:
            return None, distance

        ux = dx / distance
        uy = dy / distance
        # Nav2 的 goal checker 容差是 0.15~0.25m。若目标仅比车头前移 0.1m，
        # 控制器会立刻判"已到达"而不输出任何速度（旧逻辑 1.15~1.3m 区间的
        # 第二个不动原因）。所以强制最小前移量，且不越过人。
        advance = min(max(distance - self.follow_distance,
                          self.goal_min_advance), distance)
        goal_x = robot_x + advance * ux
        goal_y = robot_y + advance * uy
        yaw = math.atan2(target_y - goal_y, target_x - goal_x)

        goal = PoseStamped()
        goal.header.frame_id = self.global_frame
        # stamp 必须留 0（未定义），不能填 now()。
        # Nav2 planner 用 goal.header.stamp 去查 map->odom 的 TF
        # （transformPoseInTargetFrame）；若填成"发送时刻"，goal 存活
        # 几十秒后这个时间就落在 tf buffer 之外，planner 每个 BT tick 都报
        # Extrapolation into the past 并 abort，表现为「有目标但车完全不动、
        # cmd_vel 恒为 0」。stamp=0 表示"取最新可用变换"，不会腐烂。
        goal.pose.position.x = goal_x
        goal.pose.position.y = goal_y
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)
        return goal, distance

    def _request_navigation(self, goal):
        self._desired_goal = goal
        now = time.monotonic()
        if self._goal_response_future is not None or self._canceling:
            return

        if self._goal_handle is not None:
            sent_x, sent_y = self._sent_goal_xy
            moved = math.hypot(
                goal.pose.position.x - sent_x,
                goal.pose.position.y - sent_y)
            if (moved < self.goal_update_distance
                    or now - self._goal_sent_at < self.goal_update_interval):
                return
            # 直接发新目标，让 Nav2 抢占（preempt）旧目标，不再「先 cancel
            # 再 send」。NavigateToPose 收到新 goal 会自动终止旧的；旧 goal
            # 的结果回调在 _on_goal_result 开头因 goal_handle 不匹配被丢弃，
            # 所以不会误清新目标。
            #
            # 原写法要两次 action 往返（cancel 响应回来才允许 send），
            # 而 _canceling 期间 _request_navigation 直接 return，
            # load 20+ 时实测这段空窗 100~300ms，期间 Nav2 不输出速度。
            # goal_update_interval 降到 0.3s 后这个空窗占比更高，
            # 表现就是跟随过程一顿一顿（走走停停）。
            self._send_desired_goal()
            return

        if now - self._goal_request_at < self.goal_retry_interval:
            return
        self._send_desired_goal()

    def _send_desired_goal(self):
        if (not self.active or self._desired_goal is None
                or not self._goal_client.server_is_ready()):
            return
        action_goal = NavigateToPose.Goal()
        # 同上：stamp 保持 0，不要每帧刷新成 now()。
        # 刷新后如果 _send_desired_goal 只被调一次（目标稳定时就会这样），
        # 时间戳同样会腐烂。0 才是正确值。
        self._desired_goal.header.stamp.sec = 0
        self._desired_goal.header.stamp.nanosec = 0
        action_goal.pose = self._desired_goal
        self._goal_request_xy = (
            self._desired_goal.pose.position.x,
            self._desired_goal.pose.position.y)
        self._goal_request_at = time.monotonic()
        try:
            self._goal_response_future = self._goal_client.send_goal_async(
                action_goal)
            self._goal_response_future.add_done_callback(
                self._on_goal_response)
        except Exception as exc:
            self._goal_response_future = None
            self.get_logger().error(f'发送 Nav2 跟随目标失败：{exc}')

    def _on_goal_response(self, future):
        self._goal_response_future = None
        try:
            handle = future.result()
        except Exception as exc:
            self._goal_request_xy = None
            self.get_logger().error(f'Nav2 跟随目标响应失败：{exc}')
            return

        if not handle.accepted:
            self._goal_request_xy = None
            self.get_logger().warn('Nav2 拒绝了当前跟随目标')
            return

        self._goal_handle = handle
        self._sent_goal_xy = self._goal_request_xy
        self._goal_request_xy = None
        self._goal_sent_at = time.monotonic()
        self._goal_result_future = handle.get_result_async()
        self._goal_result_future.add_done_callback(
            lambda result, goal_handle=handle:
                self._on_goal_result(result, goal_handle))

        if (self._cancel_on_accept or not self.active
                or self._desired_goal is None):
            self._cancel_on_accept = False
            self._cancel_current_goal()
            return

        desired = self._desired_goal
        # 竞态保护：响应回来之前，另一条路径（换目标 / cancel_on_accept）
        # 可能已经把 _goal_request_xy 清成 None，于是 _sent_goal_xy 也是 None。
        # 以前这里直接下标取值会抛 TypeError，把整个跟随节点带崩 ——
        # 现象是「车突然彻底不动，/cerberus/task/status 也收不到了」，
        # 而 /cerberus/mode/state 仍显示 follow，很容易误判成感知问题。
        if self._sent_goal_xy is None:
            self.get_logger().warn(
                '目标已被接受，但目标坐标在此之前被清空，取消这个目标')
            self._cancel_current_goal()
            return
        moved = math.hypot(
            desired.pose.position.x - self._sent_goal_xy[0],
            desired.pose.position.y - self._sent_goal_xy[1])
        if (moved >= self.goal_update_distance
                and time.monotonic() - self._goal_sent_at
                >= self.goal_update_interval):
            # 与 _request_navigation 保持一致：直接重发让 Nav2 抢占，
            # 不走 cancel 往返。这里 _goal_sent_at 刚更新，实际极少触发，
            # 但保持单一更新策略，避免两条路径行为不一致。
            self._send_desired_goal()

    def _on_goal_result(self, future, goal_handle):
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().error(f'Nav2 跟随目标结果异常：{exc}')
            result = None

        if goal_handle is not self._goal_handle:
            return

        status = result.status if result is not None else None
        self._goal_handle = None
        self._goal_result_future = None
        self._sent_goal_xy = None
        self._canceling = False
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._desired_goal = None
        elif status not in (GoalStatus.STATUS_CANCELED,
                            GoalStatus.STATUS_SUCCEEDED):
            self.get_logger().warn(
                f'Nav2 跟随目标结束，状态码={status}')

        if self.active and self._desired_goal is not None:
            self._send_desired_goal()

    def _cancel_current_goal(self):
        if self._canceling:
            return
        if self._goal_response_future is not None:
            self._cancel_on_accept = True
            return
        if self._goal_handle is None:
            return

        self._canceling = True
        handle = self._goal_handle
        try:
            future = handle.cancel_goal_async()
            future.add_done_callback(
                lambda response, goal_handle=handle:
                    self._on_cancel_response(response, goal_handle))
        except Exception as exc:
            self._canceling = False
            self.get_logger().error(f'取消 Nav2 跟随目标失败：{exc}')

    def _on_cancel_response(self, future, goal_handle):
        if goal_handle is not self._goal_handle:
            return
        try:
            response = future.result()
        except Exception as exc:
            self._canceling = False
            self.get_logger().error(f'Nav2 取消目标请求失败：{exc}')
            return
        if not response.goals_canceling:
            self._canceling = False
            self._goal_sent_at = time.monotonic()
            self.get_logger().warn('Nav2 未接受跟随目标取消请求')

    def _cancel_navigation(self, stop=True):
        # 两种模式都在这里停车：直接控速模式没有 Nav2 目标可取消，
        # Nav2 模式则是不能用车载旧速度继续走。
        #
        # stop=False 用于「取消目标后马上要转去找人」的场景：
        # _publish_velocity(0,0) 会把 _last_v/_last_w 归零，而 _slew 每帧
        # 最多只能加快 max_accel*dt，于是搜索旋转的角速度会被永久压在
        # 3.0*0.05 = 0.15rad/s（设计值 0.35 只跑出 43%），20s 只转 172°，
        # 连半圈都不到 —— 人站在车后侧就永远找不到。
        if stop:
            self._publish_velocity(0.0, 0.0)
        self._desired_goal = None
        if self._goal_response_future is not None:
            self._cancel_on_accept = True
            return
        self._cancel_on_accept = False
        self._cancel_current_goal()

    def stop_navigation(self):
        self.active = False
        self._cancel_navigation()
        if self._goal_response_future is not None:
            rclpy.spin_until_future_complete(
                self, self._goal_response_future, timeout_sec=1.0)
        if self._goal_result_future is not None:
            rclpy.spin_until_future_complete(
                self, self._goal_result_future, timeout_sec=1.0)

    # ---------- 局部跟随（不依赖地图）---------

    def _publish_velocity(self, linear, angular):
        # 关机路径：rclpy.spin 收到 SIGINT/SIGTERM 后已自行 shutdown context，
        # 此时 finally 里的 stop_navigation 还会 publish，会撞 "publisher's
        # context is invalid"。context 没了就直接不发了（车反正要停）。
        if not rclpy.ok():
            return
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self._cmd_pub.publish(msg)
        # 零速不走斜率限制：安全优先，立即停。
        if linear == 0.0 and angular == 0.0:
            self._last_v = 0.0
            self._last_w = 0.0

    def _desaturate(self, linear, angular):
        """边前进边转向时按轮速上限等比收缩，保住转向能力。

        底盘的差速解算是
            vl = v - w*track/2,  vr = v + w*track/2
        然后【每一侧各自】夹到 ±CHASSIS_MAX_WHEEL_MMPS(500)。固件是分侧
        独立限幅的，所以某一侧先饱和时另一侧照走 —— 结果是实际角速度低于
        指令值，而调用方完全不知情。实测（track=211mm, 上限 500mm/s）：

            指令 v=0.50 w=0.90 -> 轮速 405/595 -> 实际 w=0.90 被削
            指令 v=0.50 w=0.50 -> 轮速 447/553 -> 实际 w=0.50 被削

        0.50m/s 正是 follow 的 max_linear，也就是说【只要车在满速前进，
        转向指令就会被悄悄吃掉】。人往边上快速移动时车转不过来，
        一半原因在这里，不在电机能力（纯原地旋转可达 4.739 rad/s）。

        处理办法：越限时按同一比例 k 同时缩小 v 和 w，让旁边轮刚好顶到
        上限。这样角速度是"按设计值"生效的，代价只是线速度略降 ——
        对跟随而言，转对了比跑得快重要得多。

        返回 (linear, angular)。未越限时原样返回。
        """
        half = self.track_mm / 2000.0        # m，轮距一半
        limit = self.wheel_limit / 1000.0    # m/s
        need = abs(linear) + abs(angular) * half
        if need <= limit or need <= 0.0:
            return linear, angular
        k = limit / need
        return linear * k, angular * k

    def _ramp_ratio(self, dist):
        """距离 -> 速度比例（0~1）。两种跟模式共用同一条曲线。"""
        span = self.speed_ramp_max - self.speed_ramp_min
        if span <= 0.0:
            return 1.0 if dist > self.speed_ramp_min else 0.0
        return min(1.0, max(0.0, (dist - self.speed_ramp_min) / span))

    def _slew(self, linear, angular):
        """按加速度上限把这一帧的速度从上一帧平滑过去。

        阶跃起步在履带上会打滑，轮速和 EKF 里程计也会跟着跳。
        """
        now = time.monotonic()
        dt = now - self._last_cmd_at
        if dt <= 0.0 or dt > 0.5:
            dt = 1.0 / max(self.control_rate, 1.0)
        dv_up = self.max_accel * dt
        dv_down = self.max_decel * dt
        dw = self.max_angular_accel * dt
        out_v = _clamp(linear, self._last_v - dv_down, self._last_v + dv_up)
        out_w = _clamp(angular, self._last_w - dw, self._last_w + dw)
        self._last_v = out_v
        self._last_w = out_w
        self._last_cmd_at = now
        return out_v, out_w

    def _nearest_obstacle(self, det):
        """深度图里的「非地面」最近障碍距离（米），不含跟随目标本人。

        为什么不用 /semantic_obstacles：那个节点会在每个目标脚下铺一片
        半径 1.0m 的实心地面圆盘（disc_enabled + margin_person），跟随对象
        本人就会在车前 0m 处产生"障碍"，直接把跟随锁死。

        判据：同一像素行上，地面理论距离是 camera_height/sin(θ)；
        实测深度明显小于它，说明该方向站着高于地面的东西（椅子/桌腿/鞋）。
        只统计目标框左右以外的列，避免把人腿当成障碍。
        """
        if not self.obstacle_check or self.depth_img is None:
            return None
        if self.intr is None:
            return None
        if time.monotonic() - self.depth_stamp > self.depth_timeout:
            return None
        _, fy, _, cy = self.intr
        img = self.depth_img
        h, w = img.shape
        stride = self.obstacle_stride
        v0 = int(min(h - 1, max(cy, 0.0)))
        if v0 >= h - 1:
            return None
        roi = img[v0:h:stride, ::stride].astype(np.float32)
        roi *= self.depth_scale
        if roi.size == 0:
            return None

        rows = np.arange(v0, h, stride, dtype=np.float32)
        theta = np.arctan2(rows - cy, fy)
        sin_t = np.sin(theta)
        with np.errstate(divide='ignore', invalid='ignore'):
            floor = np.where(sin_t > 1e-3, self.camera_height / sin_t, np.inf)

        cols = np.arange(0, w, stride, dtype=np.float32)
        keep = np.ones(cols.size, dtype=bool)
        if det is not None:
            left = min(det.x_min, det.x_max) - self.obstacle_box_margin_px
            right = max(det.x_min, det.x_max) + self.obstacle_box_margin_px
            keep = (cols < left) | (cols > right)
        if not keep.any():
            return None

        window = roi[:, keep]
        floor_col = floor[:, None]
        valid = (window >= self.depth_min) & (window <= self.depth_max)
        valid &= window < floor_col * self.obstacle_ground_ratio
        valid &= window < floor_col - self.obstacle_margin
        if int(valid.sum()) < self.obstacle_min_points:
            return None
        return float(window[valid].min())

    def _nearest_obstacle_cached(self, det):
        """带缓存的非地面障碍检测（最大 obstacle_interval 一次）。"""
        now = time.monotonic()
        if now - self._obstacle_at < self.obstacle_interval:
            return self._obstacle_value
        self._obstacle_at = now
        self._obstacle_value = self._nearest_obstacle(det)
        return self._obstacle_value

    def _on_nav_cmd(self, msg):
        """记录 Nav2 输出的速度，用于按目标距离限幅后转发。"""
        self._nav_cmd = (msg.linear.x, msg.angular.z, time.monotonic())

    def _publish_shaped(self, dist, scale=1.0):
        """把 Nav2 速度按「人距我多远」限幅后发出去。

        Nav2 不知道目标离车多近，所以速度曲线上限在这里做：
        v = min(Nav2想要的速度, max_linear × 距离比例 × scale)。
        人静止在 0.8m 时，Nav2 即使想开 0.20m/s，也只会输出 0.09。
        """
        v_nav, w_nav, stamp = self._nav_cmd
        if time.monotonic() - stamp > self.nav_cmd_timeout:
            # Nav2 没有新速度（目标已完成/规划失败）→ 必须归零，
            # 不能拿最后一帧的速度继续走
            self._publish_velocity(0.0, 0.0)
            return
        cap = self.max_linear * self._ramp_ratio(dist) * scale
        v = min(v_nav, cap)
        w = _clamp(w_nav, -self.max_angular, self.max_angular)
        v, w = self._desaturate(v, w)
        v, w = self._slew(v, w)
        self._publish_velocity(v, w)

    def _motion_guard(self, bearing, det):
        """返回 (速度比例 0~1, 是否必须停车, 参考距离)。

        三个窗口：
          正前方 ±safety_arc        -> 硬停（原有行为）
          转向方向 ±safety_arc      -> 硬停：人偏到侧前方时车头会转过去
          ±2.4*safety_arc(约 ±60°)  -> 侧方余量不足时按比例减速
        深度图的非地面点再补一道：雷达平面看不到的椅子/桌腿。
        """
        forward = self._scan_min(0.0, self.safety_arc)
        turning = self._scan_min(bearing, self.safety_arc)
        hard = [d for d in (forward, turning) if d is not None]
        hard_min = min(hard) if hard else None
        if hard_min is not None and hard_min < self.safety_stop:
            return 0.0, True, hard_min

        near = self._nearest_obstacle_cached(det)
        if near is not None and near < self.obstacle_stop:
            return 0.0, True, near

        wide = self._scan_min(0.0, self.safety_arc * 2.4)
        ref = hard_min if hard_min is not None else wide
        scale = 1.0
        if self.slow_margin > 0.0 and ref is not None:
            margin = ref - self.safety_stop
            if margin < self.slow_margin:
                scale = max(0.0, margin / self.slow_margin)

        if (near is not None
                and self.obstacle_slow > self.obstacle_stop
                and near < self.obstacle_slow):
            span = self.obstacle_slow - self.obstacle_stop
            scale = min(scale, max(0.0, (near - self.obstacle_stop) / span))

        if ref is None:
            ref = near
        return scale, False, ref

    def _direct_follow(self, dist, bearing, age, det):
        """只用局部信息控速：不需要 /map，也不需要 map->base_footprint 定位。

        横向靠方位误差转向，纵向靠距离误差前进；任何一项不安全就发 0。
        速度上限在本节点和 mode_manager 各限一次。
        """
        if age > self.detection_timeout:
            # lost_timeout(2s) 只用来判定状态字；控速必须在检测一断时就停，
            # 否则 0.15m/s 下会盲走 0.3m。
            self._publish_velocity(0.0, 0.0)
            self._set_state(
                'target_stale', f'{age:.1f}s 没有新检测，已停车')
            return

        scale, blocked, ref = self._motion_guard(bearing, det)
        if blocked:
            self._publish_velocity(0.0, 0.0)
            ref_text = f'{ref:.2f}m' if ref is not None else '过近'
            state, detail = self._blocked_state(ref_text)
            self._set_state(state, detail)
            return
        self._blocked_since = None

        # 检测年龄进入 uncertain 区间：降速保持朝向；单目兜底测距再乘一次
        # 可信度系数（不覆盖深度结果，只降速）。
        uncertain = age > self.uncertain_timeout
        if uncertain:
            scale *= self.uncertain_speed_scale
        scale *= self._source_scale()

        # 速度随距离线性爬升：< speed_ramp_min 不动，到 speed_ramp_max
        # 时达到 max_linear，中间按比例；人走得慢时靠近就自动减速。
        linear = self.max_linear * self._ramp_ratio(dist) * scale

        angular = 0.0
        if abs(bearing) > self.angular_deadband:
            angular = _clamp(self.angular_gain * bearing,
                             -self.max_angular, self.max_angular)

        # 人偏得太多时先原地转向：边走边转会斜切到人身上
        if abs(bearing) > self.turn_in_place_angle:
            linear = 0.0

        linear, angular = self._desaturate(linear, angular)
        linear, angular = self._slew(linear, angular)
        self._publish_velocity(linear, angular)
        self.detail = (f'd={dist:.2f}m({self.source}) b={bearing:+.2f}rad '
                       f'v={linear:.2f} w={angular:+.2f}')
        state = 'uncertain' if uncertain else 'following'
        if linear <= 0.0 and abs(angular) <= 0.0:
            self._set_state(state, self.detail + '，距离已在范围内')
        else:
            self._set_state(state, self.detail + '，局部跟随中')

    def _source_scale(self):
        """测距来源的信任系数：单目地面法低于深度，按比例降速。"""
        if self.source == 'ground':
            return self.ground_speed_scale
        return 1.0

    def _blocked_state(self, ref_text):
        """blocked 持续超过 safe_stop_hold 后升级为 safe_stop。

        持续近距离障碍说明不是单帧噪声，此时不应继续尝试绕行；
        障碍解除（进入非 blocked 分支）后自动复位。
        """
        now = time.monotonic()
        if self._blocked_since is None:
            self._blocked_since = now
        held = now - self._blocked_since
        if held >= self.safe_stop_hold:
            return ('safe_stop',
                    f'障碍 {ref_text} 持续 {held:.1f}s，已停车持续监测，'
                    '障碍解除后自动恢复')
        return 'blocked', f'障碍 {ref_text}，已停车'

    def _min_clearance(self):
        """四周（前/左/右/后）最窄的激光余量，用于判断能不能原地旋转。"""
        windows = (0.0, math.pi / 2.0, -math.pi / 2.0, math.pi)
        values = [self._scan_min(a, self.safety_arc) for a in windows]
        present = [v for v in values if v is not None]
        return min(present) if present else None

    def _search_rotate(self):
        """目标丢失后在原地缓慢旋转找人（默认转满约一圈）。

        旋转比平移安全得多：车身不动，只需要确保四周有余量。
        累计转满 search_duration 秒或四周不够空就停下；一轮走完后
        冷却 search_restart_delay 秒会自动开始下一轮（0 = 不自动重试），
        全程不需要人工介入。

        计时只累计「真正在转」的时间：被障碍挡住或雷达过期时不计，
        否则人刚走开挡住几秒就把预算耗光，之后原地不动再也不转。
        """
        if not self.search_enabled:
            self._publish_velocity(0.0, 0.0)
            self._set_state('target_lost', '目标丢失，搜索旋转已关闭')
            return
        _, fresh = self._scan_fresh()
        if not fresh:
            self._publish_velocity(0.0, 0.0)
            self._set_state('no_scan', '雷达数据过期，不旋转搜索')
            return
        if self._search_started is None:
            self._search_started = time.monotonic()
            self._search_elapsed = 0.0
            self._search_last = self._search_started
            self._search_dir_used = self._pick_search_direction()
        elapsed = self._search_elapsed
        if elapsed > self.search_duration:
            self._publish_velocity(0.0, 0.0)
            now = time.monotonic()
            if (self.search_restart_delay > 0.0
                    and self._search_started is not None
                    and now - self._search_started
                    > self.search_duration + self.search_restart_delay):
                # 一轮没找到：冷却后自动再搜一轮，不依赖人工介入
                self._search_started = None
                self._search_elapsed = 0.0
                self._search_last = None
                self._set_state(
                    'searching_person', '上一轮搜索结束，开始新一轮搜索')
            else:
                self._set_state(
                    'target_lost',
                    f'已搜索 {elapsed:.0f}s 仍未找到人，'
                    f'{self.search_restart_delay:.0f}s 后自动再搜')
            return
        clearance = self._min_clearance()
        if clearance is not None and clearance < self.search_clearance:
            self._publish_velocity(0.0, 0.0)
            # 被挡住的时间不计入预算，人一走开就能接着转
            self._search_last = time.monotonic()
            self._set_state(
                'blocked',
                f'四周余量 {clearance:.2f}m 不足 '
                f'{self.search_clearance:.2f}m，暂停搜索旋转')
            return
        # 累计有效旋转时长（只在这里推进）
        now = time.monotonic()
        if self._search_last is not None:
            self._search_elapsed += min(now - self._search_last, 0.5)
        self._search_last = now
        elapsed = self._search_elapsed
        _, angular = self._slew(0.0, self._search_rate())
        self._publish_velocity(0.0, angular)
        arrow = '左' if self._search_dir_used >= 0.0 else '右'
        self._set_state(
            'searching_person',
            f'目标丢失，向{arrow}转找人'
            f'（{elapsed:.1f}/{self.search_duration:.0f}s, '
            f'w={angular:+.2f}）')

    # ---------- 丢目标后的方向搜索 ----------

    def _pick_search_direction(self):
        """丢失瞬间决定往哪边转：+1 左 / -1 右。

        相机半 FOV 只有 30.6°，人在 1.2m 处横向可见半宽 0.71m，
        1.2m/s 侧移 0.6s 就出画。出画前最后的 bearing 和它的变化率
        就是"人往哪边走了"的完整信息。优先级：

          1. bearing 变化率（人正在往那边侧移）—— 最能反映趋势
          2. 最后看到的 bearing 符号（人从哪边出画的）
          3. search_direction 常量（没有任何线索时的兜底，旧行为）

        三者都用不上时保持旧行为，不会比现在更差。
        """
        if not self.search_follow_bearing:
            return self.search_direction
        # 角速度要足够显著才算数：检测框抖动引起的 ±0.3rad/s 不能当方向。
        # 门限取 0.25rad/s ≈ 14°/s，对应 1.2m 处 ~0.3m/s 的侧移。
        if abs(self._bearing_rate) > 0.25:
            return 1.0 if self._bearing_rate > 0.0 else -1.0
        if self._last_bearing is not None and abs(self._last_bearing) > 0.12:
            return 1.0 if self._last_bearing > 0.0 else -1.0
        return self.search_direction

    def _search_rate(self):
        """搜索时的角速度（rad/s，带符号）。

        基础值 search_angular；若丢失前观察到人在快速侧移，按
        search_bearing_gain 提上去 —— 人 1.2m/s 横走对应 1.0rad/s，
        还用 0.35rad/s 慢慢转是追不上的。

        注意这里可以放心用比跟随更大的值：原地旋转时 v=0，
        左右轮速 = ±w*track/2，不受"边前进边转向导致某侧轮饱和"的限制，
        物理上限是 500/105.5 = 4.739 rad/s。仍然夹在 max_angular 以内，
        与 mode_manager 的限幅保持一致，方便统一调参。
        """
        rate = self.search_angular
        if self.search_bearing_gain > 0.0:
            rate = max(rate, abs(self._bearing_rate) * self.search_bearing_gain)
        rate = _clamp(rate, self.search_angular, self.max_angular)
        return rate * self._search_dir_used

    def _tick(self):
        if not self.active:
            self._cancel_navigation()
            self._set_state('idle', '模式不是 follow')
            return

        if self.intr is None or not self.camera_frame:
            self._cancel_navigation()
            self._set_state('no_camera',
                            '等 /camera/color/camera_info（相机没起？）')
            return

        now = time.monotonic()
        if self.target is None:
            self._cancel_navigation()
            if self._target_transform_error:
                self._set_state('no_tf', self._target_transform_error)
            else:
                self._set_state('searching', '还没看到有效的人体检测')
            return

        dist, bearing, target_x, target_y, stamp = self.target
        age = now - stamp
        if age > self.lost_timeout:
            # 丢了人不能只干等着：先撤销 Nav2 目标（有的话），再原地转圈找人。
            # 两种模式都这么做——速度出口本来就是 cmd_vel_topic，
            # 转圈不需要 Nav2 参与。
            # stop=False：这里不能发 0 速，否则 _last_w 被清零，
            # 紧接着 _search_rotate 每帧只能加速 0.15rad/s，转不满一圈。
            self._cancel_navigation(stop=False)
            self._search_rotate()
            return
        if not (self.min_distance <= dist <= self.max_distance):
            self._cancel_navigation()
            self._set_state('rejected',
                            f'测距 {dist:.2f}m 超范围，丢弃')
            return

        front, fresh = self._scan_fresh()
        if not fresh:
            self._cancel_navigation()
            if not self._scan_warned:
                self._scan_warned = True
                self.get_logger().error(
                    f'激光超过 {self.scan_timeout:.1f}s 未更新，'
                    '已取消跟随导航；恢复雷达数据后才会继续')
            self._set_state('no_scan', '雷达数据过期，导航已取消')
            return
        if self._scan_warned:
            self._scan_warned = False
            self.get_logger().info('激光已恢复，允许继续跟随')

        if front is not None and front < self.safety_stop:
            self._cancel_navigation()
            state, detail = self._blocked_state(
                f'{front:.2f}m，小于安全距离 {self.safety_stop:.2f}m')
            self._set_state(state, detail + '；导航已取消')
            return

        if not self.use_nav2:
            self._direct_follow(dist, bearing, age, self._last_det)
            return

        # 到这里说明前方没有近障；局部模式由 _direct_follow 自己复位，
        # 这里不能提前复位，否则每周期都从 0 重新计时，safe_stop 永不触发。
        self._blocked_since = None

        if not self._goal_client.server_is_ready():
            self._cancel_navigation()
            self._set_state(
                'waiting_nav2',
                f'等待 Nav2 action server {self.navigate_to_pose_action}')
            return

        try:
            robot_transform = self._tf_buffer.lookup_transform(
                self.global_frame, self.base_frame, Time()).transform
        except TransformException as exc:
            self._cancel_navigation()
            self._set_state(
                'no_localization',
                f'无法获取 {self.global_frame} -> {self.base_frame} TF：{exc}')
            return

        goal, target_distance = self._make_goal(
            robot_transform, target_x, target_y)
        self.detail = (
            f'd={dist:.2f}m({self.source}) b={bearing:+.2f}rad '
            f'target={target_distance:.2f}m')
        if goal is None:
            self._cancel_navigation()
            self._set_state('following', self.detail + '，保持距离')
            return

        self._request_navigation(goal)
        # 目标点交给 Nav2，但实际速度按距离限幅后再转发（速度曲线仍归视觉）
        uncertain = age > self.uncertain_timeout
        shaped_scale = self._source_scale()
        if uncertain:
            shaped_scale *= self.uncertain_speed_scale
        self._publish_shaped(dist, shaped_scale)
        self._set_state(
            'uncertain' if uncertain else 'following',
            self.detail + '，Nav2 规划跟随路径')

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
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop_navigation()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
