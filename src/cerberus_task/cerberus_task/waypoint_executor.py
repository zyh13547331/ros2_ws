"""巡检 / 航点执行器：按路线文件依次向 Nav2 下发目标。

为什么需要它
------------
`mode_manager` 只做速度仲裁，`patrol` / `waypoint` 模式此前只把 Nav2 的
`cmd_vel` 转发出去，没有任何节点负责「按顺序走完一条路线」。本节点补上这块：

  路线文件 -> 依次 NavigateToPose -> 成功进下一个 / 失败重试或跳过
  mode != patrol -> 暂停并取消当前目标（不丢进度）
  mode 回到 patrol -> 从当前点继续
  /cerberus/nav/cancel -> 立即取消当前目标

与跟随节点保持同一套约定：
  * 目标 header.stamp 显式置 0，避免长时间存活后 TF 外插（见 follow_person）；
  * 收到 /cerberus/nav/cancel 由持有者自己 cancel，仲裁器不持有 handle；
  * 状态回报到 TaskStatus，外部面板可直接看进度。
"""

import math
import os

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from cerberus_msgs.msg import TaskStatus


class WaypointExecutor(Node):
    """按路线顺序执行航点，支持重试、跳过与暂停。"""

    def __init__(self):
        super().__init__('patrol_executor')

        self.declare_parameter('route_file', '')
        # 走完最后一个点后是否从头再来。室内巡检常开，演示时建议关。
        self.declare_parameter('loop', False)
        # 每个点默认停留时间（s），点位可用 pause 覆盖
        self.declare_parameter('default_pause', 0.0)
        # 单个点失败后重试次数；用完仍失败时按 skip_on_failure 处理
        self.declare_parameter('max_retries', 1)
        self.declare_parameter('skip_on_failure', True)
        # 只有该模式下执行；与 mode_manager 的模式名一致
        self.declare_parameter('mode_name', 'patrol')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('mode_state_topic', '/cerberus/mode/state')
        self.declare_parameter('nav_cancel_topic', '/cerberus/nav/cancel')
        self.declare_parameter('status_topic', '/cerberus/task/status')
        self.declare_parameter('navigate_to_pose_action', '/navigate_to_pose')
        self.declare_parameter('control_rate', 5.0)

        self.loop = bool(self.get_parameter('loop').value)
        self.default_pause = float(self.get_parameter('default_pause').value)
        self.max_retries = max(0, int(self.get_parameter('max_retries').value))
        self.skip_on_failure = bool(
            self.get_parameter('skip_on_failure').value)
        self.mode_name = str(self.get_parameter('mode_name').value).strip().lower()
        self.global_frame = str(self.get_parameter('global_frame').value)
        control_rate = max(1.0, float(self.get_parameter('control_rate').value))

        self.waypoints = self._load_route(
            str(self.get_parameter('route_file').value))
        self.index = 0
        self.retries = 0
        self.active = False
        self.done = False
        self.state = 'idle'
        self.detail = '等待模式切换'
        # 暂停到何时（单调时钟）；0 表示不暂停
        self._pause_until = 0.0
        self._goal_handle = None
        self._goal_response_future = None
        self._goal_result_future = None

        self._client = ActionClient(
            self, NavigateToPose,
            str(self.get_parameter('navigate_to_pose_action').value))
        self.status_pub = self.create_publisher(
            TaskStatus, str(self.get_parameter('status_topic').value), 10)
        self.create_subscription(
            String, str(self.get_parameter('mode_state_topic').value),
            self._on_mode, 10)
        self.create_subscription(
            String, str(self.get_parameter('nav_cancel_topic').value),
            self._on_nav_cancel, 10)
        self.create_service(Trigger, '/cerberus/task/skip', self._on_skip)

        self.create_timer(1.0 / control_rate, self._tick)
        self.create_timer(0.5, self._publish_status)

        self.get_logger().info(
            f'航点执行器已启动：{len(self.waypoints)} 个点，'
            f'mode={self.mode_name}，loop={self.loop}')

    # ------------------------------------------------------------------ 输入

    def _load_route(self, path: str):
        """读路线文件。缺文件不是错误：允许先起节点、后补路线。"""
        if not path:
            try:
                from ament_index_python.packages import get_package_share_directory
                path = os.path.join(
                    get_package_share_directory('cerberus_task'),
                    'config', 'patrol_route.yaml')
            except Exception:                       # noqa: BLE001 - 包未安装
                path = ''
        path = os.path.expanduser(path)
        if not path or not os.path.isfile(path):
            self.get_logger().warn(
                f'没有可用的路线文件（{path or "未指定"}），'
                'patrol 模式下不会有任何导航目标')
            return []
        try:
            with open(path, 'r', encoding='utf-8') as handle:
                data = yaml.safe_load(handle) or {}
        except (OSError, yaml.YAMLError) as exc:
            self.get_logger().error(f'路线文件解析失败：{exc}')
            return []
        raw = data.get('waypoints') or []
        points = []
        for item in raw:
            if not isinstance(item, dict):
                continue
            try:
                x = float(item['x'])
                y = float(item['y'])
            except (KeyError, TypeError, ValueError):
                self.get_logger().warn(f'跳过非法航点：{item!r}')
                continue
            yaw = item.get('yaw')
            if yaw is None:
                yaw = math.radians(float(item.get('yaw_deg', 0.0)))
            points.append({
                'x': x,
                'y': y,
                'yaw': float(yaw),
                'label': str(item.get('label', '')),
                'pause': float(item.get('pause', self.default_pause)),
            })
        self.get_logger().info(f'路线已加载：{path}（{len(points)} 个点）')
        return points

    def _on_mode(self, msg):
        active = str(msg.data).strip().lower() == self.mode_name
        if active == self.active:
            return
        self.active = active
        if active:
            self.get_logger().info('航点执行已启用')
            if self.done and not self.loop:
                # 上一轮已经走完，重新进入模式视为一次新的巡检
                self.index = 0
                self.retries = 0
                self.done = False
            self._pause_until = 0.0
            self._set_state('patrol', '开始执行路线')
        else:
            self.get_logger().info('航点执行已停用')
            self._cancel_current()

    def _on_nav_cancel(self, msg):
        reason = str(msg.data).strip() or '未说明原因'
        self.get_logger().info(f'收到导航撤销通知（{reason}），取消当前目标')
        self._cancel_current()
        self._set_state('idle', f'导航已撤销：{reason}')

    def _on_skip(self, request, response):
        if not self.waypoints:
            response.success = False
            response.message = '没有可跳过的航点'
            return response
        if self.index >= len(self.waypoints):
            response.success = False
            response.message = '路线已执行完'
            return response
        self.get_logger().warn(f'人工跳过航点 #{self.index + 1}')
        skipped = self.index + 1
        self._cancel_current()
        self._advance('已跳过')
        response.success = True
        response.message = f'已跳过航点 #{skipped}'
        return response

    # ------------------------------------------------------------------ 控制

    def _tick(self):
        if not self.active:
            return
        if not self.waypoints:
            self._set_state('no_route', '路线文件为空')
            return
        if self.done:
            self._set_state('finished', '路线已执行完')
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now < self._pause_until:
            return
        if (self._goal_handle is not None
                or self._goal_response_future is not None):
            return
        if not self._client.server_is_ready():
            self._set_state('waiting_nav2', '等待 Nav2 action server')
            return
        self._send_goal(self.index)

    def _send_goal(self, index):
        point = self.waypoints[index]
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = self.global_frame
        # stamp=0 = 取最新可用变换；填 now() 会在目标存活后腐烂（见 README）
        pose.header.stamp.sec = 0
        pose.header.stamp.nanosec = 0
        pose.pose.position.x = point['x']
        pose.pose.position.y = point['y']
        pose.pose.orientation.z = math.sin(point['yaw'] / 2.0)
        pose.pose.orientation.w = math.cos(point['yaw'] / 2.0)
        goal.pose = pose

        label = point['label'] or f'#{index + 1}'
        self._set_state(
            'patrol',
            f'{label} ({point["x"]:.2f}, {point["y"]:.2f})')
        try:
            self._goal_response_future = self._client.send_goal_async(goal)
            self._goal_response_future.add_done_callback(
                self._on_goal_response)
        except Exception as exc:                    # noqa: BLE001
            self._goal_response_future = None
            self.get_logger().error(f'发送航点失败：{exc}')

    def _on_goal_response(self, future):
        self._goal_response_future = None
        try:
            handle = future.result()
        except Exception as exc:                    # noqa: BLE001
            self.get_logger().error(f'航点响应失败：{exc}')
            self._retry_or_skip('响应失败')
            return
        if not handle.accepted:
            self.get_logger().warn('Nav2 拒绝了该航点')
            self._retry_or_skip('目标被拒绝')
            return
        self._goal_handle = handle
        self._goal_result_future = handle.get_result_async()
        self._goal_result_future.add_done_callback(self._on_goal_result)

    def _on_goal_result(self, future):
        self._goal_handle = None
        self._goal_result_future = None
        try:
            status = future.result().status
        except Exception as exc:                    # noqa: BLE001
            self.get_logger().error(f'航点结果失败：{exc}')
            self._retry_or_skip('结果异常')
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.retries = 0
            pause = float(self.waypoints[self.index].get('pause', 0.0))
            # 先推进到下一个点（_advance 会复位暂停），再按上一个点的
            # pause 设停留时间，否则停留时间会被立刻清掉。
            self._advance('已到达')
            if pause > 0.0 and not self.done:
                now = self.get_clock().now().nanoseconds * 1e-9
                self._pause_until = now + pause
            return
        self.get_logger().warn(f'航点执行失败，status={status}')
        self._retry_or_skip(f'status={status}')

    def _retry_or_skip(self, reason):
        if self.retries < self.max_retries:
            self.retries += 1
            self.get_logger().info(
                f'重试航点 #{self.index + 1}（{self.retries}/{self.max_retries}）')
            self._set_state('patrol', f'{reason}，重试中')
            return
        self.retries = 0
        if not self.skip_on_failure:
            self._set_state('failed', f'{reason}，已停止巡检')
            self.active = False
            return
        self.get_logger().warn(f'跳过航点 #{self.index + 1}（{reason}）')
        self._advance(f'失败已跳过：{reason}')

    def _advance(self, note):
        self.index += 1
        if self.index >= len(self.waypoints):
            if self.loop:
                self.index = 0
                self._set_state('patrol', '一轮完成，从头开始')
            else:
                self.done = True
                self._set_state('finished', f'路线已执行完（{note}）')
            return
        self._pause_until = 0.0
        self._set_state(
            'patrol', f'{note}，前往 #{self.index + 1}/{len(self.waypoints)}')

    def _cancel_current(self):
        handle = self._goal_handle
        self._goal_handle = None
        self._goal_result_future = None
        if handle is None:
            return
        try:
            handle.cancel_goal_async()
        except Exception as exc:                    # noqa: BLE001
            self.get_logger().warn(f'取消目标失败：{exc}')

    # ------------------------------------------------------------------ 输出

    def _set_state(self, state, detail):
        self.detail = detail
        if state != self.state:
            self.get_logger().info(f'巡检状态 {self.state} -> {state}（{detail}）')
            self.state = state
            self._publish_status()

    def _publish_status(self):
        msg = TaskStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'patrol'
        msg.state = self.state
        total = max(1, len(self.waypoints))
        msg.progress = min(1.0, self.index / total)
        msg.message = self.detail
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._cancel_current()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
