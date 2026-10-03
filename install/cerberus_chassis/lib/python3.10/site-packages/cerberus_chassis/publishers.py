# ROS 发布者封装
import math
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus, Range


class Publishers:
    """把 imu / gps/fix / ultrasonic/* 几路发布者打包，只做消息填充与发布。"""

    def __init__(self, node: Node):
        self.node = node
        self.pub_imu = node.create_publisher(Imu, 'imu', 10)
        self.pub_gps = node.create_publisher(NavSatFix, 'gps/fix', 10)
        self.pub_us_l = node.create_publisher(Range, 'ultrasonic/left', 10)
        self.pub_us_c = node.create_publisher(Range, 'ultrasonic/center', 10)
        self.pub_us_r = node.create_publisher(Range, 'ultrasonic/right', 10)

    def publish_imu(self, f, stamp):
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = 'imu_link'
        q = self._euler_to_quat(f.roll, f.pitch, f.yaw)
        # 四元数需逐分量写入 x/y/z/w
        imu.orientation.x = q[0]
        imu.orientation.y = q[1]
        imu.orientation.z = q[2]
        imu.orientation.w = q[3]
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
