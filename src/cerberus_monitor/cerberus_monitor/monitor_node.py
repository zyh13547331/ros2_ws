# 远程监控节点：ROS 数据 <-> MQTT 桥
#
# 上行（ROS -> MQTT）：
#   task_status  -> <prefix>/<device_id>/task_status
#   odom 周期采样 -> <prefix>/<device_id>/position
# 下行（MQTT -> ROS）：
#   <prefix>/<device_id>/command -> task_command
#
# 只做「搬运 + 字段映射」，不含业务判断。broker 不可达时节点照常运行，
# 连接与重连由 mqtt_client.MqttClient 负责。
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from cerberus_msgs.msg import TaskCommand, TaskStatus
from nav_msgs.msg import Odometry

from .mqtt_client import MqttClient


class MonitorNode(Node):
    """把关键遥测上行到 MQTT、把云端命令下行到 ROS 的桥节点。

    依赖：
      MqttClient                  纯 MQTT 封装（连接/重连/收发），不感知 ROS
      cerberus_msgs/TaskStatus    上行：任务状态
      nav_msgs/Odometry           上行：位姿来源
      cerberus_msgs/TaskCommand   下行：任务命令

    线程模型：MQTT 网络线程里跑 on_command 回调并向 ROS 发布；rclpy 的
    Publisher 线程安全，且下行只有单订阅者、单话题，故不再额外加锁。
    """

    def __init__(self):
        super().__init__('cerberus_monitor')

        # ---- 参数声明（默认值与 config/monitor_params.yaml 保持一致） ----
        self.declare_parameter('broker_host', '10.50.240.172')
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
        self.declare_parameter('position_interval', 2.0)
        self.declare_parameter('task_status_topic', 'task_status')
        self.declare_parameter('odom_topic', 'odom')
        self.declare_parameter('task_command_topic', 'task_command')

        param = self.get_parameter
        broker_host = param('broker_host').value
        broker_port = param('broker_port').value
        device_id = param('device_id').value
        # MQTT client id 留空则回退用 device_id；同 broker 上多机必须唯一
        client_id = param('mqtt_client_id').value or device_id
        prefix = param('mqtt_topic_prefix').value
        position_interval = float(param('position_interval').value)

        # 主题统一由 <prefix>/<device_id> 派生，避免各处硬编码
        self.topic_status = f'{prefix}/{device_id}/task_status'
        self.topic_position = f'{prefix}/{device_id}/position'
        self.topic_command = f'{prefix}/{device_id}/command'

        # ---- MQTT 连接 ----
        self.mqtt = MqttClient(
            broker_host, broker_port, client_id=client_id,
            keepalive=param('keepalive').value, qos=param('qos').value,
            username=param('username').value, password=param('password').value,
            logger=self.get_logger(),
            tls=bool(param('mqtt_tls').value),
            ca_certs=str(param('mqtt_ca_certs').value),
            tls_insecure=bool(param('mqtt_tls_insecure').value))
        self.mqtt.connect()

        # ---- 上行订阅 ----
        self.create_subscription(
            TaskStatus, param('task_status_topic').value, self.on_task_status, 10)
        self.create_subscription(
            Odometry, param('odom_topic').value, self.on_odom, 10)

        # ---- 下行发布 ----
        self.pub_command = self.create_publisher(
            TaskCommand, param('task_command_topic').value, 10)
        self.mqtt.subscribe(self.topic_command, self.on_command)

        # 最近一帧里程计；位姿上报是周期采样，没有新数据就不发
        self.latest_odom = None
        if position_interval > 0.0:
            self.create_timer(position_interval, self.report_position)
        else:
            self.get_logger().info('position_interval <= 0, position uplink disabled')

        self.get_logger().info(
            f'cerberus_monitor started: broker={broker_host}:{broker_port}, '
            f'client_id={client_id}, '
            f'topics={self.topic_status} | {self.topic_position} | {self.topic_command}')

    # ---- 上行：任务状态 ----
    def on_task_status(self, msg):
        """TaskStatus -> JSON 立即上报。

        注意字段名对齐 TaskStatus.msg：是 state 而不是 status，
        并附带 header.frame_id 供云端解释 current_pose 的坐标系。
        """
        self.mqtt.publish(self.topic_status, {
            'task_id': msg.task_id,
            'state': msg.state,
            'progress': msg.progress,
            'message': msg.message,
            'frame_id': msg.header.frame_id,
        })
        self.get_logger().info(
            f'Uplink task_status: id={msg.task_id} state={msg.state} '
            f'progress={msg.progress:.2f}')

    # ---- 上行：位姿 ----
    def on_odom(self, msg):
        """只缓存，不立即上报：上报节奏由 report_position 定时器统一控制。"""
        self.latest_odom = msg

    def report_position(self):
        """周期上报最近一帧位姿（位置 + 四元数）；还没有里程计数据时跳过。"""
        if self.latest_odom is None:
            self.get_logger().debug('no odom yet, skip position uplink')
            return

        pose = self.latest_odom.pose.pose
        pos, ori = pose.position, pose.orientation
        self.mqtt.publish(self.topic_position, {
            'x': pos.x, 'y': pos.y, 'z': pos.z,
            'qx': ori.x, 'qy': ori.y, 'qz': ori.z, 'qw': ori.w,
        })
        self.get_logger().info(
            f'Uplink position: x={pos.x:.2f} y={pos.y:.2f} z={pos.z:.2f}')

    # ---- 下行：任务命令 ----
    def on_command(self, data):
        """MQTT JSON -> TaskCommand 并发布；非 JSON 对象的报文丢弃并告警。"""
        if not isinstance(data, dict):
            self.get_logger().warning(
                f'Downlink ignored, not a JSON object: {data!r}')
            return

        cmd = TaskCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.task_id = str(data.get('task_id', ''))
        cmd.command_type = str(data.get('command_type', ''))
        cmd.target_location = str(data.get('target_location', ''))
        cmd.order_id = str(data.get('order_id', ''))
        cmd.payload = str(data.get('payload', ''))
        self.pub_command.publish(cmd)
        self.get_logger().info(
            f'Downlink task_command: id={cmd.task_id} type={cmd.command_type}')


def main(args=None):
    rclpy.init(args=args)
    node = MonitorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl+C(SIGINT) 会走 KeyboardInterrupt；rclpy 自己安装的 SIGTERM
        # 处理器会先关掉 context 并让 spin 抛 ExternalShutdownException。
        # 两种情况都不该再用手动 shutdown 兜底。
        pass
    finally:
        # 先停 MQTT 网络线程，再销毁节点，避免回调访问已销毁的发布者
        node.mqtt.stop()
        node.destroy_node()
        # signal 触发的关闭可能已经 rcl_shutdown 过了，重复调用会抛 RCLError
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
