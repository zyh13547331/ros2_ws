"""模式仲裁器：多功能平台的速度总线 + 模式开关。

为什么必须有它
--------------
这辆车要做三件事，每件事出速度的方式完全不同：

  follow    跟随人搬货    视觉测人位置，Nav2 规划避障路径
  waypoint  目标点导航    Nav2 点到点（语音/远程下发；后续可换 GPS 航点）

Nav2 是所有移动模式唯一的速度生成器；模式节点只负责向 Nav2 提交目标。

本办法：Nav2 将速度发到 cmd_vel，由本节点在移动模式下转发到 cmd_vel_mux，
底盘只订 cmd_vel_mux。
于是任何时刻最多只有一个源在驱动底盘；想加第四个模式，只需在
SOURCES 表里加一行 + 起一个新的 <mode>_node，其余链路完全不动。

  源话题                谁在发
  -------------------   ----------------------------------------
  cmd_vel                Nav2 经 velocity_smoother 平滑后的输出
  （内部）cmd_vel_nav    controller_server 的原始输出，未经平滑
  ---------- 下游 ----------
  cmd_vel_mux           本节点输出 -> chassis_driver 订阅

为什么所有移动模式都共用 Nav2 的 cmd_vel：
Nav2 那套（代价地图 + DWB）本来就是室内避障和室外点到点需要的东西，
跟随、巡检和点到点的差别只在"谁来决定目标点"，不在"怎么走"。

注意必须用 cmd_vel（velocity_smoother 的输出）而不是 cmd_vel_nav：
后者是 controller_server 的原始输出，没有加减速限制。底盘直接吃未经平滑的
速度，在 0.2m/s 下每帧跳变会把货甩出去，也更容易打滑。

对外接口（三个模式共用的插座）
------------------------------
  服务  /cerberus/mode/set_mode    cerberus_msgs/srv/SetMode
  服务  /cerberus/mode/get_mode    std_srvs/srv/Trigger
  话题  /cerberus/mode/state       std_msgs/String（当前模式，1Hz 心跳）
  话题  /cerberus/task/command     cerberus_msgs/msg/TaskCommand（外部下发）
  话题  /cerberus/task/status      cerberus_msgs/msg/TaskStatus（各模式回报）

切模式时本节点还会顺手把视觉白名单切掉（跟随保留人员和常见障碍物，巡检要一堆），
省 NPU。不想要这个副作用就设 auto_vision:=false。

安全兜底
--------
* 当前源超过 source_timeout 没心跳 -> 立刻发 0（节点崩了车不能继续冲）
* 切模式瞬间先发 0 并静默 switch_blank 秒，把旧模式残留的速度排空
* 所有源统一按 max_linear/max_angular 再限一次幅（双保险，防止某个模式
  自己忘了限）
"""

import time

import rclpy
from cerberus_msgs.msg import TaskCommand, TaskStatus
from cerberus_msgs.srv import SetMode, SetVision
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

# 允许的模式。idle = 松开手刹但不给速度；estop = 软急停，拒绝任何速度。
# teleop = 远程人工接管，转发 cmd_vel_teleop（cerberus_monitor/remote_bridge 发）。
# 没有 teleop 模式时，人工控制帧会被仲裁器当成「非激活源」丢掉并改发 0，
# 表现就是网页上按前进、车不动——这是必须存在的第四个速度源。
MODES = ('idle', 'follow', 'waypoint', 'estop', 'teleop')

# 这些模式会向 Nav2 派发导航目标，离开时必须广播撤销。
NAV_MODES = ('follow', 'waypoint')

# "保持视觉白名单不变"的哨兵。rclpy 的 declare_parameter(name, []) 会把参数
# 声明成 NOT_SET 类型，get_parameter().value 直接抛
# ParameterUninitializedException（切到 teleop 时整个节点崩过）。
# 所以默认值不能是空列表，用一个永远不进白名单的占位名，读取时过滤掉。
KEEP_CLASSES = '__keep__'

# 每个源话题的标签，仅用于日志，和模式名一一对应。
SOURCE_LABEL = {
    'cmd_vel': 'nav2',
    'cmd_vel_nav': 'nav2-raw',
    'cmd_vel_teleop': 'teleop',
}


def _clamp(value, low, high):
    """把 value 夹到 [low, high]。low 允许为负。"""
    return max(low, min(high, value))


def _is_moving(twist, eps=1e-3):
    """判断一条 Twist 是否在要求车动起来（用于"非激活源仍在发速度"告警）。"""
    return (abs(twist.linear.x) > eps or abs(twist.linear.y) > eps
            or abs(twist.angular.z) > eps)


class ModeManager(Node):
    """模式仲裁器：把当前模式的 cmd_vel 源转发到 cmd_vel_mux。"""

    def __init__(self):
        super().__init__('mode_manager')

        # ---- 模式与速度源 ----
        self.declare_parameter('initial_mode', 'idle')
        # 每个模式对应哪个源话题。想换源只改这里，不用改代码。
        self.declare_parameter('source_follow', 'cmd_vel')
        self.declare_parameter('source_waypoint', 'cmd_vel')
        # 远程人工接管的源。必须与 cerberus_monitor 的 teleop_topic 一致，
        # system.launch.py 里两边默认都是 cmd_vel_teleop。
        self.declare_parameter('source_teleop', 'cmd_vel_teleop')
        # 最终输出，chassis_driver 的 cmd_vel 要 remap 到这个名字
        self.declare_parameter('output_topic', 'cmd_vel_mux')
        # 离开移动模式时广播的导航撤销通知（std_msgs/String，内容为原因）。
        # 本节点只订阅速度、不持有 Nav2 goal handle，无法直接 cancel；
        # 由 follow_person / remote_bridge 订阅后各自撤销持有的目标，
        # 避免模式已经切走、Nav2 行为树还在执行旧目标。
        self.declare_parameter('cancel_topic', '/cerberus/nav/cancel')

        # ---- 节奏与安全 ----
        # 20Hz：Nav2 velocity_smoother 以 10Hz 输出，仲裁器保持最新速度
        self.declare_parameter('control_rate', 20.0)
        # 源心跳超时。跟随节点 20Hz 发、Nav2 10Hz 发，0.4s 相当于漏 4~8 帧
        # 才判定断线 —— 既不会被偶发卡顿误伤，又能在真断线时半秒内停下
        self.declare_parameter('source_timeout', 0.4)
        # 切模式后静默多久，用来排空旧模式还在管道里的那几帧。
        # 0.25 -> 0.5：取消目标到 Nav2 停止出速度之间的往返（action 取消 +
        # controller 收尾）实测可到 0.3~0.4s，0.25s 会漏掉尾速。
        self.declare_parameter('switch_blank', 0.5)
        # 兜底限幅，必须 >= 各模式自己的限幅，否则会把正常的指令削掉
        self.declare_parameter('max_linear', 0.50)
        self.declare_parameter('max_linear_reverse', 0.10)
        self.declare_parameter('max_angular', 0.80)

        # ---- 视觉联动 ----
        # 切模式顺手切视觉白名单，省 NPU。设 false 则完全不碰视觉节点。
        self.declare_parameter('auto_vision', True)
        # idle/estop 时是否关掉视觉。关掉能让整套视觉（取流+推理）停下来，
        # 但重新开会有 1~2s 空窗，教学演示时若频繁切换可设 false
        self.declare_parameter('vision_off_when_idle', True)
        # 各模式的默认类别白名单。不写某模式 = 不改白名单（保持全类别）
        self.declare_parameter('classes_follow', ['person'])
        self.declare_parameter('classes_waypoint', ['person', 'car'])
        # teleop 默认不改白名单（空列表 = 保持当前），人工开的时候视觉
        # 继续给操作员看着，关掉反而更危险。
        # 用哨兵而不是 []：空列表默认值在 rclpy 里会变成 NOT_SET（见 KEEP_CLASSES）。
        self.declare_parameter('classes_teleop', [KEEP_CLASSES])

        self.mode = 'idle'
        self.output_topic = self.get_parameter(
            'output_topic').value
        self.control_rate = float(self.get_parameter('control_rate').value)
        self.source_timeout = float(self.get_parameter('source_timeout').value)
        self.switch_blank = float(self.get_parameter('switch_blank').value)
        self.max_linear = float(self.get_parameter('max_linear').value)
        self.max_linear_reverse = float(
            self.get_parameter('max_linear_reverse').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        self.auto_vision = bool(self.get_parameter('auto_vision').value)

        # 模式 -> 源话题
        self.sources = {
            'follow': self.get_parameter('source_follow').value,
            'waypoint': self.get_parameter('source_waypoint').value,
            'teleop': self.get_parameter('source_teleop').value,
        }
        # 同一话题可能被多个模式共用（跟随/waypoint 都用 cmd_vel），
        # 去重后只订阅一次，省 DDS 订阅者
        unique_sources = sorted(set(self.sources.values()))

        # ---- 状态 ----
        # src -> (单调时刻, Twist)。每个源只留最新一帧，旧帧没有价值：
        # 转发的是"当前指令"，不是历史
        self._rx = {}
        # 记录每个源最近一次"非激活却还在发速度"的告警时刻，用来节流
        self._warned_at = {}
        self._blank_until = 0.0
        self._mode_since = time.monotonic()
        # 源断线告警的状态位：只在翻转时打日志，避免 20Hz 刷屏
        self._rx_starved = False
        # 各源累计被丢弃的帧数，切换模式时打印出来，便于确认"互斥真的生效了"
        self._dropped = {src: 0 for src in unique_sources}

        self.pub = self.create_publisher(Twist, self.output_topic, 10)
        self.state_pub = self.create_publisher(
            String, '/cerberus/mode/state', 10)
        self.cancel_topic = str(self.get_parameter('cancel_topic').value)
        self._cancel_pub = self.create_publisher(String, self.cancel_topic, 10)

        # 每个源都订阅上（哪怕当前不用）：动态增删订阅者会带来发现延迟，
        # 切模式的瞬间正好是最需要指令连贯的时候
        for src in unique_sources:
            self.create_subscription(
                Twist, src,
                lambda msg, s=src: self._on_source(s, msg), 10)

        self.create_service(SetMode, '/cerberus/mode/set_mode',
                            self._on_set_mode)
        self.create_service(Trigger, '/cerberus/mode/get_mode',
                            self._on_get_mode)

        # 视觉热切用，延迟创建：视觉没起时也不能报错
        self._vision_client = self.create_client(
            SetVision, '/cerberus/vision/set_vision')

        # 外部下发的任务指令只做转发 + 记录，具体含义由各模式节点解释
        self.create_subscription(TaskCommand, '/cerberus/task/command',
                                 self._on_command, 10)
        self.status_pub = self.create_publisher(
            TaskStatus, '/cerberus/task/status', 10)

        self.create_timer(1.0 / self.control_rate, self._tick)
        # 状态心跳 1Hz：外部（UI/监控）靠它判断模式管理器还活着，
        # 而不是靠"还能不能切模式"
        self.create_timer(1.0, self._publish_state)

        initial = str(self.get_parameter('initial_mode').value).lower()
        if initial not in MODES:
            self.get_logger().warn(
                f'initial_mode={initial!r} 非法，按 idle 启动；'
                f'可选 {"/".join(MODES)}')
            initial = 'idle'
        self.mode = initial

        self.get_logger().info(
            f'模式仲裁器已启动：mode={self.mode}，输出 -> {self.output_topic}，'
            f'源 {self.sources}')
        self._publish_state()

    # ---------- 输入 ----------

    def _on_source(self, src, msg):
        """任一模式的速度源。非激活源的帧直接丢弃并计数。"""
        now = time.monotonic()
        active_src = self.sources.get(self.mode)
        if src != active_src:
            self._dropped[src] = self._dropped.get(src, 0) + 1
            # 非激活源还在发速度 = 有节点没听到模式切换，是真正的 bug，
            # 必须让人看见；但按 5s 节流，否则 20Hz 会把日志洗掉
            if _is_moving(msg) and now - self._warned_at.get(src, 0.0) > 5.0:
                self._warned_at[src] = now
                self.get_logger().warn(
                    f'{SOURCE_LABEL.get(src, src)} 在非激活状态下输出速度'
                    f'（当前模式 {self.mode}），已丢弃。'
                    f'如果是刚切模式，属于排空期，可忽略')
            return
        self._rx[src] = (now, msg)

    def _on_command(self, msg):
        """任务指令透传：记一条日志，然后按 header.frame_id 里的模式名转给状态。

        本节点不解释 command_type，那是各模式节点的事。这里只做广播，
        让"外部 APP -> 任务层 -> 模式节点"这条链路先通起来。
        """
        self.get_logger().info(
            f'收到任务指令 task_id={msg.task_id!r} '
            f'type={msg.command_type!r} target={msg.target_location!r} '
            f'payload={msg.payload!r}')
        if msg.header.frame_id and msg.header.frame_id != self.mode:
            self.get_logger().warn(
                f'任务指令的 header.frame_id={msg.header.frame_id!r} '
                f'与当前模式 {self.mode} 不一致，已忽略')

    # ---------- 输出 ----------

    def _tick(self):
        """20Hz：选源 -> 限幅 -> 发布。所有安全判断都收敛在这一个函数里。"""
        twist = Twist()          # 默认就是全 0，任何异常分支都发它
        now = time.monotonic()

        if self.mode in ('idle', 'estop'):
            pass                 # 全 0
        elif now < self._blank_until:
            pass                 # 切模式后的静默窗口
        else:
            src = self.sources[self.mode]
            entry = self._rx.get(src)
            if entry is None:
                self._starve_warn(src, '还没收到过任何速度指令')
            elif now - entry[0] > self.source_timeout:
                self._starve_warn(
                    src, f'已 {now - entry[0]:.2f}s 没更新'
                         f'（超时 {self.source_timeout:.2f}s）')
            else:
                self._rx_starved = False
                twist = self._clamp(entry[1])

        self.pub.publish(twist)

    def _starve_warn(self, src, reason):
        """源断线告警。只在状态翻转时打，避免 20Hz 刷屏。"""
        if self._rx_starved:
            return
        self._rx_starved = True
        self.get_logger().warn(
            f'模式 {self.mode} 的速度源 {src} 断线：{reason}，底盘已停车')

    def _clamp(self, src_twist):
        """兜底限幅。各模式自己也会限，这里是最后一道，防止某个模式忘了。"""
        out = Twist()
        out.linear.x = _clamp(src_twist.linear.x,
                              -self.max_linear_reverse, self.max_linear)
        out.linear.y = 0.0            # 差速底盘没有横移，直接清零
        out.linear.z = 0.0
        out.angular.x = 0.0
        out.angular.y = 0.0
        out.angular.z = _clamp(src_twist.angular.z,
                               -self.max_angular, self.max_angular)
        return out

    def _publish_state(self):
        """广播当前模式。1Hz 心跳 + 每次切换各发一次。"""
        msg = String()
        msg.data = self.mode
        self.state_pub.publish(msg)

    # ---------- 模式切换 ----------

    def _switch(self, mode):
        old = self.mode
        if old == mode:
            return False
        dropped = {SOURCE_LABEL.get(s, s): n
                   for s, n in self._dropped.items() if n}
        self.mode = mode
        self._mode_since = time.monotonic()
        # 先发一帧 0 再静默：旧模式最后那几帧速度不能带进新模式
        self.pub.publish(Twist())
        self._blank_until = self._mode_since + self.switch_blank
        self._rx.clear()
        self._rx_starved = False
        for key in self._dropped:
            self._dropped[key] = 0
        self.get_logger().info(
            f'模式切换 {old} -> {mode}'
            + (f'；本次 {old} 期间丢弃了 {dropped}' if dropped else ''))
        self._publish_state()

        # 离开会向 Nav2 派发目标的模式时，通知目标持有人撤销。
        # 不撤销的话，waypoint -> idle 之后 bt_navigator 仍会按旧目标出速度，
        # 下次切回来还会接着跑一条已经过期的路径。
        if old in NAV_MODES:
            self._cancel_pub.publish(String(data=f'mode {old} -> {mode}'))
            self.get_logger().info(
                f'已广播导航撤销 {self.cancel_topic}（{old} -> {mode}）')

        # 切到一个"源上根本没人在发"的模式是最常见的困惑来源，
        # 尤其是启动任务层时 Nav2 没启动：
        # 此时仲裁器会一直发 0（这是对的，安全），但日志只有一条
        # "源断线"，看不出根因。所以这里直接点名。
        src = self.sources.get(mode)
        if src is not None and self.count_publishers(src) == 0:
            self.get_logger().warn(
                f'模式 {mode} 的速度源 {src} 上没有任何发布者。'
                f'车辆会保持静止（仲裁器会一直发 0 速度）。'
                f'移动模式需要 Nav2 提供规划速度，请先启动定位与 Nav2')
        return True

    def _on_set_mode(self, request, response):
        mode = str(request.mode).strip().lower()
        if mode not in MODES:
            response.success = False
            response.message = (f'未知模式 {mode!r}，可选：{"/".join(MODES)}')
            return response

        changed = self._switch(mode)
        # 视觉联动是“顺手做的事”，它出错绝不能把模式服务搞挂：
        # rclpy 的服务回调抛异常直接杀掉节点，一次 vision 参数异常就会
        # 连带丢掉整个仲裁器（现场表现是切 teleop 后车彻底不动）。
        try:
            note = self._apply_vision(mode, request)
        except Exception as exc:      # noqa: BLE001 - 保节点优先
            self.get_logger().error(f'视觉联动失败（已忽略）：{exc}')
            note = f'视觉联动失败：{exc}'
        response.success = True
        response.message = (f'已切到 {mode}' if changed
                            else f'当前已是 {mode}')
        if note:
            response.message += '；' + note
        return response

    def _on_get_mode(self, request, response):
        response.success = True
        hold = time.monotonic() - self._mode_since
        response.message = f'{self.mode}（已保持 {hold:.1f}s）'
        return response

    # ---------- 视觉联动 ----------

    def _apply_vision(self, mode, request):
        """切模式顺手切视觉：idle/estop 关掉省 CPU，其余模式只留本模式要的类别。

        返回值是要拼进服务响应的一句说明，不需要改视觉时返回空串。

        为什么不看 request.vision_enabled：
        ROS 2 服务里没赋值的 bool 就是 false，调用方只想切模式时这个字段必然
        是 false，照它执行会把视觉误关掉。所以开关完全由 mode 决定，
        而 request.enable_classes 非空时以调用方为准（课上手填类别很方便）。
        """
        if not self.auto_vision:
            return ''
        if not self._vision_client.service_is_ready():
            return '视觉节点不在线，未联动'

        want_enabled = True
        if mode in ('idle', 'estop'):
            want_enabled = not bool(
                self.get_parameter('vision_off_when_idle').value)

        classes = [c for c in request.enable_classes if c]
        if not classes and mode not in ('idle', 'estop'):
            classes = [c for c in
                       (self.get_parameter(f'classes_{mode}').value or [])
                       if c and c != KEEP_CLASSES]

        req = SetVision.Request()
        req.enabled = want_enabled
        req.confidence_threshold = 0.0     # 哨兵：不修改
        req.infer_interval = 0             # 哨兵：不修改
        req.set_classes = bool(classes)
        req.enable_classes = classes

        future = self._vision_client.call_async(req)
        future.add_done_callback(
            lambda fut, m=mode: self._on_vision_done(fut, m))

        if not want_enabled:
            return '视觉已关闭'
        if classes:
            return f'视觉白名单 -> {classes}'
        return ''

    def _on_vision_done(self, future, mode):
        try:
            result = future.result()
        except Exception as exc:               # noqa: BLE001 - 只用于日志
            self.get_logger().warn(f'切模式后设置视觉失败：{exc}')
            return
        if result is None:
            self.get_logger().warn('切模式后设置视觉：无响应')
        elif not result.success:
            self.get_logger().warn(f'切模式后设置视觉被拒：{result.message}')
        else:
            self.get_logger().info(f'视觉已跟随模式 {mode}：{result.message}')


def main(args=None):
    rclpy.init(args=args)
    node = ModeManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # 退出前把底盘松开。Ctrl-C 后没人再发 cmd_vel，底盘自己的看门狗
        # 也会停，但这里显式发一帧 0 更稳妥（看门狗可能被设成 0 关掉了）
        try:
            node.pub.publish(Twist())
        except Exception:                      # noqa: BLE001
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
