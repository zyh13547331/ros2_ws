# ROS 发布者封装
import math
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu, NavSatFix, NavSatStatus, Range

from cerberus_chassis.x5_protocol import FLAG_IMU_STALE


class Publishers:
    """把 imu / gps/fix / ultrasonic/* 几路发布者打包，只做消息填充与发布。"""

    def __init__(self, node: Node, imu_yaw_sign: float = 1.0):
        self.node = node
        # 固件 yaw 方向与 ROS/REP-103 相反（实测：发 +1.2rad/s 左转，IMU 角速度
        # 为负），这里统一乘上符号，保证与 odom 一致
        self.imu_yaw_sign = imu_yaw_sign
        self.pub_imu = node.create_publisher(Imu, 'imu', 10)
        self.pub_gps = node.create_publisher(NavSatFix, 'gps/fix', 10)
        self.pub_us_l = node.create_publisher(Range, 'ultrasonic/left', 10)
        self.pub_us_c = node.create_publisher(Range, 'ultrasonic/center', 10)
        self.pub_us_r = node.create_publisher(Range, 'ultrasonic/right', 10)
        self.pub_batt = node.create_publisher(BatteryState, 'battery_state', 10)
        # 固件上行帧里没有角速度，用 yaw 差分估计给 EKF 用
        self._last_yaw = None
        self._last_yaw_time = None
        self._yaw_rate = 0.0

    def publish_imu(self, f, stamp):
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = 'imu_link'
        q = self._euler_to_quat(f.roll, f.pitch, f.yaw * self.imu_yaw_sign)
        # 四元数需逐分量写入 x/y/z/w
        imu.orientation.x = q[0]
        imu.orientation.y = q[1]
        imu.orientation.z = q[2]
        imu.orientation.w = q[3]

        # yaw 差分得到角速度（一阶低通），EKF 需要 angular_velocity
        yaw_rad = math.radians(f.yaw * self.imu_yaw_sign)
        now = stamp.sec + stamp.nanosec * 1e-9
        if self._last_yaw_time is not None:
            dt = now - self._last_yaw_time
            if 1e-4 < dt < 0.5:
                dyaw = yaw_rad - self._last_yaw
                while dyaw > math.pi:
                    dyaw -= 2.0 * math.pi
                while dyaw < -math.pi:
                    dyaw += 2.0 * math.pi
                self._yaw_rate += 0.3 * (dyaw / dt - self._yaw_rate)
        self._last_yaw = yaw_rad
        self._last_yaw_time = now
        imu.angular_velocity.z = self._yaw_rate

        # 协方差：roll/pitch 与加速度不可信，yaw 可用，角速度只有 z
        imu.orientation_covariance = [
            1e6, 0.0, 0.0,
            0.0, 1e6, 0.0,
            0.0, 0.0, 0.01,
        ]
        imu.angular_velocity_covariance = [
            1e6, 0.0, 0.0,
            0.0, 1e6, 0.0,
            0.0, 0.0, 0.02,
        ]
        imu.linear_acceleration_covariance = [
            1e6, 0.0, 0.0,
            0.0, 1e6, 0.0,
            0.0, 0.0, 1e6,
        ]
        # 固件报 IMU 过期时，这一步发的其实是一个「冻结的旧值」。绝不能让它
        # 带着 0.01 的方差进 EKF——那等于把航向钉死在这个旧值上，车真转了
        # odom->base_footprint 的 yaw 也不变，SLAM 的位姿先验全错，地图会变成
        # 从一点发散的放射状。
        # 按 REP-145，协方差首元素置 -1 表示「该字段不可用」，
        # robot_localization 会直接跳过，改用轮速提供的 vyaw 兜底。
        if f.flags & FLAG_IMU_STALE:
            imu.orientation_covariance[0] = -1.0
            imu.angular_velocity_covariance[0] = -1.0
            self._last_yaw = None      # 断流后重新起算，避免跳变
            self._last_yaw_time = None
            self._yaw_rate = 0.0
        self.pub_imu.publish(imu)

    def publish_gps(self, f, stamp):
        # 无定位时 /gps/fix 不发布
        if f.gps_fix == 0:
            return
        gps = NavSatFix()
        gps.header.stamp = stamp
        gps.header.frame_id = 'gps_link'
        gps.latitude = f.latitude
        gps.longitude = f.longitude
        gps.altitude = f.altitude
        # NavSatStatus: -1=NO_FIX 0=FIX 1=SBAS 2=GBAS。gps_fix=2 是差分定位，对应 SBAS
        if f.gps_fix == 1:
            gps.status.status = NavSatStatus.STATUS_FIX
        else:
            gps.status.status = NavSatStatus.STATUS_SBAS_FIX
        gps.status.service = NavSatStatus.SERVICE_GPS
        self.pub_gps.publish(gps)

    def publish_battery(self, f, stamp):
        """电池电压/电量。固件 batt_mv=0 表示采样未就绪，此时只发 present=False。"""
        msg = BatteryState()
        msg.header.stamp = stamp
        msg.header.frame_id = 'base_link'
        voltage = f.batt_voltage_v
        percent = f.batt_percent
        msg.present = voltage is not None
        msg.voltage = float('nan') if voltage is None else voltage
        msg.percentage = float('nan') if percent is None else percent / 100.0
        if msg.present:
            msg.cell_voltage = [voltage]
            msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
            # 只有电压，没有电流传感器，不可判定充/放电
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
            msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD
        else:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
            msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        self.pub_batt.publish(msg)

    def publish_ultrasonic(self, f, stamp):
        # frame_id 必须与 URDF 里的 link 名一致（ultrasonic_*_link），否则 TF 接不上
        self.publish_one_range(self.pub_us_l, f.us_left, 'ultrasonic_left_link', stamp)
        self.publish_one_range(self.pub_us_c, f.us_center, 'ultrasonic_center_link', stamp)
        self.publish_one_range(self.pub_us_r, f.us_right, 'ultrasonic_right_link', stamp)

    def publish_one_range(self, pub, distance_cm, frame_id, stamp):
        # 0xFFFF 表示该路无有效读数
        if distance_cm == 0XFFFF:
            return
        msg = Range()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = 0.26
        msg.min_range = 0.02
        msg.max_range = 4.0
        msg.range = distance_cm/100.0
        pub.publish(msg)

    @staticmethod
    def _euler_to_quat(roll, pitch, yaw):
        roll = math.radians(roll)
        pitch = math.radians(pitch)
        yaw = math.radians(yaw)
        cy, sy = math.cos(yaw*0.5), math.sin(yaw*0.5)
        cp, sp = math.cos(pitch*0.5), math.sin(pitch*0.5)
        cr, sr = math.cos(roll*0.5), math.sin(roll*0.5)
        return [
            sr*cp*cy - cr*sp*sy,   # x
            cr*sp*cy + sr*cp*sy,   # y
            cr*cp*sy - sr*sp*cy,   # z
            cr*cp*cy + sr*sp*sy,   # w
        ]
