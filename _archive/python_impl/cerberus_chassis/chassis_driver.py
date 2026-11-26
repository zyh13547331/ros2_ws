import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster

from cerberus_chassis.serial_link import SerialLink
from cerberus_chassis.odom_integrator import OdomIntegrator
from cerberus_chassis.publishers import Publishers
from cerberus_chassis.safety import SafetyManager
from cerberus_chassis.velocity_intent import VelocityIntent
from cerberus_chassis.diagnostics import ChassisDiagnostics
from cerberus_chassis.seq_recovery import StaleSeqRecovery
from cerberus_chassis.x5_protocol import CHASSIS_MAX_WHEEL_MMPS, FLAG_MOTION_EN


class ChassisDriver(Node):
    """底盘驱动节点：串口收发、里程计、传感器发布、看门狗与安全/诊断。

    对外接口：
      订阅 cmd_vel；发布 odom、imu、gps/fix、ultrasonic/*、diagnostics
      发布 TF odom -> base_link
      服务 chassis/estop (SetBool)、chassis/clear_fault (Trigger)
    """

    def __init__(self):
        super().__init__('chassis_driver')

        # 串口参数
        # RDK X5 的 40pin UART1 对应 /dev/ttyS1；不要误用系统调试口 /dev/ttyS0。
        # 接线：X5 Pin 8 (TX) -> GD32 PA3 (USART2_RX)
        #       X5 Pin 10 (RX) -> GD32 PA2 (USART2_TX)
        #       GND 共地。接口为 3.3V TTL，不要直连 5V 串口信号。
        # 接成 TX->TX、RX->RX 会完全静默（0 字节），容易误判成“没接好”。
        self.declare_parameter('port', '/dev/cerberus_chassis')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('track_mm', 211)
        # cmd_vel 看门狗超时(s)，0=关闭。判定与恢复见 velocity_intent.py
        self.declare_parameter('cmd_timeout', 0.5)
        # 轮速死区（mm/s）：低于 wheel_deadband_mmps 的目标会被抬到该值；
        # 低于 wheel_deadband_floor_mmps 视为噪声直接归零。
        # 实测这台底盘：90mm/s 轮子仍不转（空载），100mm/s 才起转，取 110 留余量。
        self.declare_parameter('wheel_deadband_mmps', 110.0)
        self.declare_parameter('wheel_deadband_floor_mmps', 20.0)
        # 下行序号落盘文件。固件有跨会话重放保护，序号必须续上（见 down_seq.py）
        self.declare_parameter('seq_file', '~/.ros/cerberus_chassis_seq')
        # 是否发布 odom->base_footprint。启用 EKF（robot_localization）时必须置
        # false：同一对 TF 不能有两个发布者，否则位姿会来回跳
        self.declare_parameter('publish_tf', True)
        # 固件 IMU 的 yaw 方向与 ROS 相反，默认取反；若换固件后可置 false
        self.declare_parameter('imu_invert_yaw', True)

        # ---- 发布降频 ----
        # 上行帧约 100Hz，原来每帧把 odom/imu/gps/3 路超声全发一遍（约 600 条/s）。
        # Python 每条消息都要序列化 + DDS 拷贝，实测底盘进程独占整机 29% CPU；
        # 板子只有 3 核而 load 常年 20+，EKF 和 Nav2 就是被这个挤到丢帧的。
        # 降频对下游没有影响：EKF 跑 20Hz、costmap 5Hz、amcl 只用 /scan。
        self.declare_parameter('odom_rate', 50.0)      # /odom + odom->base_footprint
        self.declare_parameter('imu_rate', 50.0)       # /imu
        self.declare_parameter('gps_rate', 1.0)        # /gps/fix
        self.declare_parameter('ultrasonic_rate', 10.0)  # /ultrasonic/*
        self.declare_parameter('battery_rate', 1.0)    # /battery_state

        # 模块初始化
        self.serial = SerialLink(
            self.get_parameter('port').value,
            self.get_parameter('baud').value,
            seq_file=os.path.expanduser(self.get_parameter('seq_file').value),
        )
        # 序号落盘失败会让重启后出现“底盘不响应”的盲区，必须告警
        if self.serial.seq_.persist_error is not None:
            self.get_logger().warn(
                f'下行序号落盘失败({self.serial.seq_.persist_error})，'
                f'重启后可能出现底盘不响应的盲区，见 down_seq.py')
        self.odom = OdomIntegrator(self.get_parameter('track_mm').value)
        self._spike_drops_seen = 0   # 只为在尖峰丢弃计数变化时打一条节流日志

        # 发布降频用的周期表与上次发布时间（秒）。见上面参数声明处的说明。
        self._pub_period = {
            key: 1.0 / max(0.1, float(self.get_parameter(key + '_rate').value))
            for key in ('odom', 'imu', 'gps', 'ultrasonic', 'battery')
        }
        self._pub_last = {}
        self.pubs = Publishers(
            self,
            imu_yaw_sign=(
                -1.0 if bool(self.get_parameter('imu_invert_yaw').value) else 1.0))
        self.safety = SafetyManager()
        self.track_mm = self.get_parameter('track_mm').value
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        # 不发布 TF 时干脆不创建广播者：否则 /tf 上会多出一个空发布者，
        # Foxglove/tf2_monitor 里看起来像“有两个节点抢 odom”，排查时很干扰
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        # 速度意图：左右轮目标速度、差速解算与限幅、cmd_vel 看门狗
        # 轮速死区：底盘电机/固件在低于 ~90mm/s 时轮子完全不转（2026-11-21 实测），
        # 所以低于死区的目标要抬到死区（否则 Nav2 低速段只发指令不走），
        # 低于地板值（20mm/s）的当噪声直接归零，避免原地咕涌。
        self.intent = VelocityIntent(
            self.track_mm,
            CHASSIS_MAX_WHEEL_MMPS,
            self.get_parameter('cmd_timeout').value,
            deadband_mmps=float(self.get_parameter('wheel_deadband_mmps').value),
            deadband_floor_mmps=float(
                self.get_parameter('wheel_deadband_floor_mmps').value),
            logger=self.get_logger(),
        )
        # 诊断上报与状态/故障变化日志
        self.diag = ChassisDiagnostics(self, self.serial, self.safety, self.intent)
        # “下行序号被判旧命令丢弃”的自动恢复，见 seq_recovery.py
        self.seq_recovery = StaleSeqRecovery(self.serial.seq_, self.get_logger())

        # 关机标志：置 True 后串口线程的帧回调立即返回，避免 destroy_node()
        # 之后还在 publish 触发 "publisher's context is invalid"（满载板上
        # serial.stop() 的 join 会超时，线程还在 publish，必须靠这个标志兜底）。
        self._stopping = False

        # 里程计发布者
        from nav_msgs.msg import Odometry
        self.pub_odom = self.create_publisher(Odometry, 'odom', 10)

        # 订阅 cmd_vel
        self.sub_cmd_vel = self.create_subscription(
            Twist,
            'cmd_vel',
            self.on_cmd,
            10
        )

        # 安全服务
        self.create_service(SetBool, 'chassis/estop', self.on_estop)
        self.create_service(Trigger, 'chassis/clear_fault', self.on_clear)

        # 串口帧回调
        self.serial.on_frame(self.on_frame_received)
        self.serial.start()

        # 下行定时器 20ms（50Hz）
        self.create_timer(0.02, self.tx_tick)
        # 诊断上报 1Hz，不必与遥测同频
        self.create_timer(1.0, self.diag_tick)

        self.get_logger().info('Chassis driver node started')

    # 串口帧到达
    def on_frame_received(self, f):
        # Ctrl-C 后串口线程还会把已收到的几帧回调进来，此时 context 已失效，
        # 继续 publish 会刷一串 "publisher's context is invalid" 的 traceback。
        # 只查 rclpy.ok() 不够：destroy_node() 在 join 超时的线程还在 publish
        # 时就执行了，句柄失效但 context 可能仍 ok，故用 _stopping 显式拦。
        if self._stopping or not rclpy.ok():
            return
        now = self.get_clock().now().to_msg()
        # 缓存最新帧，并在状态/故障码变化时打日志
        self.diag.on_frame(f)
        # 检查“下行序号被判旧命令丢弃”，必要时前跳下行序号。
        # 固件在“收到合法帧但不采纳命令”时仍会报 RUN + MOTION_EN，
        # 所以必须把目标轮速与实际轮速一起交给它判断（见 seq_recovery.py）。
        left, right = self.intent.targets()
        self.seq_recovery.observe(
            self.safety.is_enabled(), f.state,
            motion_enabled=bool(f.flags & FLAG_MOTION_EN),
            target_mmps=max(abs(left), abs(right)),
            speed_mmps=max(abs(f.speed_left), abs(f.speed_right)))

        # 底盘不在受控运行状态时撤销速度意图。
        # 这里不能用「一帧不受控就立刻 clear()」：上行 100Hz、下行只有 50Hz，
        # 底盘被反向保护拒绝 / 刚使能还没进 RUN / 正在降速的瞬间都可能短暂不带
        # MOTION_EN，立刻 clear 会把刚下发的目标擦掉，20ms 后下行就发 0，
        # 表现为「命令被吃掉、偶发不动」。observe_motion_allowed 会等够宽限期
        # 才撤（详见 velocity_intent.py）
        if self.intent.observe_motion_allowed(f.motion_allowed):
            self.get_logger().warn(
                '底盘持续不在受控运行状态，已撤销速度意图',
                throttle_duration_sec=5.0)

        # 里程计
        # speed_left/right 只在底盘为 RUN 时可积分：非 RUN 时固件会把这两个字段冻结在
        # 最后一次 RUN 的值上，直接积分会让 /odom 在车静止时持续漂移
        if f.motion_allowed:
            v, w = self.odom.update(f.speed_left, f.speed_right)
        else:
            v, w = self.odom.update(0, 0)
        # 尖峰丢弃计数持续增长说明上行速度里有毛刺，用节流日志提示
        if self.odom.spike_drops != self._spike_drops_seen:
            self._spike_drops_seen = self.odom.spike_drops
            self.get_logger().warn(
                f'odom: 上行速度尖峰已丢弃 {self.odom.spike_drops} 次（限幅/中位数滤波）',
                throttle_duration_sec=5.0)
        odom_msg = self.odom.to_odom(now)
        odom_msg.twist.twist.linear.x = v
        odom_msg.twist.twist.angular.z = w

        # 积分仍按每帧做（上面 update），只有“发布”降频：
        # 少发几十条 /odom 不影响精度，状态一直在最新。
        now_s = now.sec + now.nanosec * 1e-9
        if self._due('odom', now_s):
            self.pub_odom.publish(odom_msg)
            if self.tf_broadcaster is not None:
                self.tf_broadcaster.sendTransform(self.odom.to_tf(now))

        # 传感器（各自按 gps_rate / ultrasonic_rate 等独立降频）
        if self._due('imu', now_s):
            self.pubs.publish_imu(f, now)
        if self._due('gps', now_s):
            self.pubs.publish_gps(f, now)
        if self._due('ultrasonic', now_s):
            self.pubs.publish_ultrasonic(f, now)
        if self._due('battery', now_s):
            self.pubs.publish_battery(f, now)

    def _due(self, key: str, now_s: float) -> bool:
        """按 _pub_period 判断这一路该不该发，返回 True 时同时记下时间。

        时间基准按周期累加，而不是记成“本次触发时刻”。上行约 104Hz、
        周期 20ms，若记触发时刻，第 3 帧（19.2ms）不够、第 4 帧（28.8ms）
        才发，余量被丢掉，实际只有 ~35Hz。累加基准能把余量带到下一轮，
        稳定落在标称频率上。间隔超过两个周期（断流/卡顿）时重新对齐，
        避免追帧连发。
        """
        period = self._pub_period[key]
        last = self._pub_last.get(key)
        if last is not None and now_s - last < period:
            return False
        if last is None or now_s - last >= 2.0 * period:
            self._pub_last[key] = now_s
        else:
            self._pub_last[key] = last + period
        return True

    # == cmd_vel 回调 ==
    def on_cmd(self, msg: Twist):
        # 差速解算 + 限幅 + 喂看门狗；收到指令即置使能位
        self.intent.update_from_twist(msg)
        self.safety.set_enable(True)

    # == 下行定时器（50Hz）==
    def tx_tick(self):
        # 看门狗：超时则关使能位，底盘进 DISABLED 软停车。
        # check_timeout 只在状态跳变那一刻返回 True，日志不会被 20ms 周期刷屏
        if self.intent.check_timeout():
            self.get_logger().warn(
                f'cmd_vel timeout {self.intent.age:.2f}s > '
                f'{self.intent.timeout_s:.2f}s, stopping chassis (watchdog)')
            self.safety.set_enable(False)
        flags = self.safety.build_flags()
        if not self.serial.is_alive():
            # 失联时连同速度意图一起清掉，否则链路一恢复就会按旧目标速度冲出去
            self.intent.clear()
            self.serial.send_down(0, 0, flags)
            return
        # 一次取出左右目标：分两次读会被 100Hz 的接收线程插进来改掉，
        # 有可能发出「左轮用新目标、右轮用旧目标」的错位帧
        v_left, v_right = self.intent.targets()
        self.serial.send_down(v_left, v_right, flags)

    # 诊断上报定时器回调（汇总与分级判定见 diagnostics.py）
    def diag_tick(self):
        self.diag.publish()

    # == 服务 ==
    # 急停：data=true 锁存急停并撤销速度意图；data=false 解除锁存。
    # 解除后不会自动使能，需要新的 cmd_vel 才会动
    def on_estop(self, req, resp):
        if req.data:
            self.safety.estop()
            self.intent.clear()
            self.get_logger().warn('E-STOP requested via service (latched)')
        else:
            self.safety.clear_estop()
            self.get_logger().warn(
                'E-STOP latch cleared via service (waiting for cmd_vel)')
        resp.success = True
        return resp

    # 清除底盘锁存故障
    def on_clear(self, req, resp):
        self.safety.clear_fault()
        self.get_logger().warn('clear_fault requested via service')
        resp.success = True
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ChassisDriver()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            # 先置停止标志让在途回调立刻返回，再停串口线程（join 会等它退出），
            # 最后才 destroy_node，避免线程 publish 撞上已销毁的 publisher。
            node._stopping = True
            node.serial.stop()
            node.destroy_node()
        # rclpy.spin 收到 SIGINT/SIGTERM 时已自行 shutdown 过 context，
        # 再调一次会抛 "rcl_shutdown already called"。
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
