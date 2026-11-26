# 底盘诊断上报 + 状态变化日志
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node

from cerberus_chassis.x5_protocol import (
    FAULT_NAMES, RESET_REASON_NAMES, FLAG_US_STALE, FLAG_IMU_STALE,
)


class ChassisDiagnostics:
    """把固件自检字段与上位机侧状态汇总成 DiagnosticArray 发到 /diagnostics，
    并在底盘状态/故障码变化时打日志，供 rqt_robot_monitor 与上层监控读取。

    依赖（全部只读使用）：
      node   rclpy 节点，用于建发布者、取时钟、打日志
      serial SerialLink，取链路存活状态与下行序号
      safety SafetyManager，取使能位与急停锁存状态
      intent VelocityIntent，取目标速度与看门狗状态
    """

    def __init__(self, node: Node, serial, safety, intent):
        self.node = node
        self.serial = serial
        self.safety = safety
        self.intent = intent
        # 标准诊断话题，rqt_robot_monitor 会直接聚合它
        self.pub_diag = node.create_publisher(DiagnosticArray, 'diagnostics', 10)
        self.last_frame = None      # 最近一帧上行遥测，None 表示还没收到过
        self.last_state = None      # 用于只在状态变化时打日志
        self.last_fault_code = None  # 用于只在故障码变化时打日志
        self.last_flags = None      # 用于只在 flags 变化时打日志

    # 每帧上行帧到达时调用：缓存最新帧，并在状态/故障码变化时留日志
    def on_frame(self, f):
        self.last_frame = f
        # 状态跳变留痕
        if f.state != self.last_state:
            self.node.get_logger().info(
                f'chassis state -> {f.state_name} '
                f'(flags={",".join(f.flag_names) or "-"})')
            self.last_state = f.state
        # flags 只在链路/避障/急停/传感器过期时变化，比较稀疏；
        # 但它是判断“下行是否被固件接受”的主要依据，变化时报一条不会刷屏
        if f.flags != self.last_flags:
            self.node.get_logger().info(
                f'chassis flags -> {",".join(f.flag_names) or "-"} '
                f'(state={f.state_name})')
            self.last_flags = f.flags
        # 故障码变化留痕，用 ERROR 级别便于 rosout 监控抓到
        if f.fault_code != self.last_fault_code:
            self.last_fault_code = f.fault_code
            if f.fault_code != 0:
                self.node.get_logger().error(
                    f'chassis fault: {FAULT_NAMES.get(f.fault_code, f.fault_code)} '
                    f'(reset_reason='
                    f'{RESET_REASON_NAMES.get(f.reset_reason, f.reset_reason)})')

    # 定时调用（1Hz）：汇总并发布一帧诊断
    def publish(self):
        f = self.last_frame
        age = self.intent.age
        values = {
            'link_alive': self.serial.is_alive(),
            'cmd_vel_age_s': (round(age, 3) if age is not None else None),
            'cmd_timeout_s': self.intent.timeout_s,
            'cmd_timeout_active': self.intent.expired,
            'enabled': self.safety.is_enabled(),
            'estop_latched': self.safety.is_estop_latched(),
            'target_left_mmps': self.intent.left,
            'target_right_mmps': self.intent.right,
            'down_seq': self.serial.seq_.value,  # 下行序号，可判断 20ms 定时器是否还在跑
        }
        if f is None:
            # 一帧上行都没收到：排查串口/波特率/接线
            level = DiagnosticStatus.WARN
            message = 'no uplink frame received yet'
        else:
            values.update({
                'seq': f.seq,
                't_ms': f.t_ms,
                'state': f.state_name,
                'flags': ','.join(f.flag_names) or '-',
                'fault_code': FAULT_NAMES.get(f.fault_code, f.fault_code),
                'reset_reason': RESET_REASON_NAMES.get(f.reset_reason, f.reset_reason),
                # 这两个字段只在 state=RUN 时可信：非 RUN 时固件会冻结它们。
                # 这里保留原值便于排查，另给一个字段标明当前是否可信。
                'speed_left_mmps': f.speed_left,
                'speed_right_mmps': f.speed_right,
                'speed_trustworthy': f.motion_allowed,
                'us_age_ms': f.us_age_ms,
                'imu_age_ms': f.imu_age_ms,
                'gps_fix': f.gps_fix,
                'gps_sat': f.gps_sat,
                'batt_mv': f.batt_mv,          # 0 = ADC 采样未就绪
                'batt_v': f.batt_voltage_v,    # None = 未就绪
                'batt_pct': f.batt_percent,    # None = 未知（固件报 0xFF）
                'rx_err_cnt': f.rx_err_cnt,
                'tx_drop_cnt': f.tx_drop_cnt,
            })
            # 判定顺序按严重程度：锁存故障 > 急停 > 失联 > 数据过期 > 正常
            if f.fault_code != 0:
                level = DiagnosticStatus.ERROR
                message = f'fault: {FAULT_NAMES.get(f.fault_code, f.fault_code)}'
            elif f.state == 4:
                level = DiagnosticStatus.WARN
                message = 'ESTOP latched'  # 4=ESTOP，见 x5_protocol.STATE_NAMES
            elif not self.serial.is_alive():
                level = DiagnosticStatus.ERROR
                message = 'uplink timeout (link lost)'
            elif f.flags & FLAG_US_STALE:
                level = DiagnosticStatus.WARN
                message = 'ultrasonic data stale (FLAG_US_STALE)'
            elif f.flags & FLAG_IMU_STALE:
                level = DiagnosticStatus.WARN
                message = 'imu data stale (FLAG_IMU_STALE)'
            else:
                level = DiagnosticStatus.OK
                message = 'ok'
        self._publish(level, message, values)

    # 按 DiagnosticArray 格式打包发出
    def _publish(self, level, message: str, values: dict):
        arr = DiagnosticArray()
        arr.header.stamp = self.node.get_clock().now().to_msg()
        st = DiagnosticStatus()
        st.name = 'chassis_driver: chassis'
        st.hardware_id = 'x5_stm32_chassis'
        st.level = level
        st.message = message
        for key, value in values.items():
            kv = KeyValue()
            kv.key = str(key)
            kv.value = str(value)
            st.values.append(kv)
        arr.status.append(st)
        self.pub_diag.publish(arr)
