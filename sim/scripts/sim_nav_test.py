#!/usr/bin/env python3
"""sim/scripts/sim_nav_test.py —— 仿真全链路自动化用例：SLAM + Nav2 点到点导航

流程：
  1. 清理残留进程，起 `ros2 launch cerberus_sim sim.launch.py use_slam:=true use_nav:=true`
     （日志写 sim/logs/nav_test_launch.log）；
  2. 等 /odom、/map 和 navigate_to_pose action server 就绪（等 Navig2 生命周期激活）；
  3. 依次发多个 map 坐标系目标点，等待成功，并用 TF map->base_footprint 检查
     实际到位误差；
  4. 结果写 sim/logs/nav_test_result.json，全部通过返回 0。

用法：
  source /opt/ros/humble/setup.bash
  source build/native/install/setup.bash
  source build/sim/install/setup.bash
  python3 sim/scripts/sim_nav_test.py
"""

import json
import math
import os
import subprocess
import sys
import time

os.environ.setdefault('ROS_DOMAIN_ID', '0')

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateToPose
from lifecycle_msgs.srv import GetState
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = os.path.join(SIM_ROOT, 'logs')
os.makedirs(LOG_DIR, exist_ok=True)
LAUNCH_LOG = os.path.join(LOG_DIR, 'nav_test_launch.log')
RESULT_JSON = os.path.join(LOG_DIR, 'nav_test_result.json')

# (x, y, yaw) in map frame；公寓场景（10m×7m）三个自由点：
#   (2.2, 0.3)  穿过 1.2m 客厅↔厨房门洞到餐区北侧
#   (-1.6,-0.4) 回客厅中部
#   (-2.0, 2.3) 穿过 1.0m 卧室门洞到卧室地毯区
# 布局与净空由 sim/scripts/test_apartment_world.py 校验。
GOALS = [
    (2.2, 0.3, 0.0),
    (-1.6, -0.4, 0.0),
    (-2.0, 2.3, 0.0),
]

GOAL_TIMEOUT = 90.0
SERVER_TIMEOUT = 120.0
POS_TOL = 0.30     # Nav2 xy_goal_tolerance=0.15 + SLAM 漂移余量
YAW_TOL = 0.40     # Nav2 yaw_goal_tolerance=0.20 + 余量


def kill_stale():
    patterns = [
        ['pkill', '-f', 'ros2 launch cerberus_sim'],
        ['pkill', '-f', 'lib/cerberus_sim/'],
        ['pkill', '-f', 'ros2 topic pub'],
        ['pkill', '-f', 'ros2 topic echo'],
        ['pkill', '-f', 'ros2 action send_goal'],
    ]
    for cmd in patterns:
        subprocess.run(cmd, capture_output=True)
    for exe in ('gzserver', 'gzclient'):
        subprocess.run(['pkill', '-x', exe], capture_output=True)
    time.sleep(1.0)
    for exe in ('gzserver', 'gzclient'):
        subprocess.run(['pkill', '-9', '-x', exe], capture_output=True)
    for pat in ('spawn_entity.py', 'robot_state_publisher', 'slam_toolbox',
                'nav2_controller', 'nav2_planner', 'nav2_bt_navigator',
                'nav2_behaviors', 'nav2_smoother', 'nav2_waypoint_follower',
                'nav2_velocity_smoother', 'nav2_lifecycle_manager',
                'component_container'):
        subprocess.run(['pkill', '-9', '-f', pat], capture_output=True)
    time.sleep(1.0)


class NavTest(Node):
    def __init__(self):
        super().__init__('sim_nav_test')
        self.odom = None
        self.map = None
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, 1)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.lifecycle_clients = {}
        for name in ('bt_navigator', 'controller_server', 'planner_server',
                     'behavior_server', 'smoother_server',
                     'velocity_smoother'):
            self.lifecycle_clients[name] = self.create_client(
                GetState, f'/{name}/get_state')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _on_odom(self, msg):
        self.odom = msg

    def _on_map(self, msg):
        self.map = msg

    def pose_in_map(self):
        try:
            tr = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time())
            t = tr.transform.translation
            q = tr.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return (t.x, t.y, yaw)
        except Exception:
            return None


def spin_for(node, sec):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def wait_for(pred, node, timeout, what):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if pred():
            return True
        rclpy.spin_once(node, timeout_sec=0.1)
    print(f'[navtest] timeout waiting for {what} ({timeout:.0f}s)')
    return False


def yaw_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def all_nav_active(node):
    """Nav2 的 action server 在 configure 阶段就存在，但节点未 activate 时会拒单；
    所以必须逐个查 lifecycle 状态，全部为 active(3) 才能发目标。"""
    for name, cli in node.lifecycle_clients.items():
        if not cli.service_is_ready():
            return False
        fut = cli.call_async(GetState.Request())
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 0.5:
            rclpy.spin_once(node, timeout_sec=0.02)
        if not fut.done() or fut.result() is None:
            return False
        if fut.result().current_state.id != 3:
            return False
    return True


def main():
    kill_stale()
    logf = open(LAUNCH_LOG, 'w')
    proc = subprocess.Popen(
        ['ros2', 'launch', 'cerberus_sim', 'sim.launch.py',
         'use_slam:=true', 'use_nav:=true'],
        stdout=logf, stderr=subprocess.STDOUT)

    rclpy.init()
    node = NavTest()
    results = []
    ok_all = True
    try:
        ready = wait_for(
            lambda: (node.odom is not None and node.map is not None
                     and node.client.server_is_ready()),
            node, SERVER_TIMEOUT, 'odom + /map + navigate_to_pose server')
        if not ready:
            print('[navtest] FAIL: stack not ready')
            return 1
        # 【2026-12-30】60 -> 150：全量回归连跑 19 项后机器负载高，Nav2 的
        # change_state 响应会变慢（实测偶发 "failed to send response to
        # /bt_navigator/change_state (timeout)"，60s 内没激活完 → 假失败；
        # 单独重跑同用例 3/3 PASS）。放宽等待避免时序抖动。
        active = wait_for(
            lambda: all_nav_active(node), node, 150.0,
            'Nav2 lifecycle nodes active')
        if not active:
            print('[navtest] FAIL: Nav2 lifecycle not active')
            return 1

        # 再等一小会儿让 TF 链和生命周期稳定
        wait_for(lambda: node.pose_in_map() is not None, node, 10.0,
                 'TF map->base_footprint')
        spin_for(node, 1.0)

        for i, (gx, gy, gyaw) in enumerate(GOALS):
            start = node.pose_in_map()
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = node.get_clock().now().to_msg()
            goal.pose.pose.position.x = gx
            goal.pose.pose.position.y = gy
            goal.pose.pose.orientation.z = math.sin(gyaw / 2.0)
            goal.pose.pose.orientation.w = math.cos(gyaw / 2.0)

            t0 = time.monotonic()
            send_future = node.client.send_goal_async(goal)
            while not send_future.done() and time.monotonic() - t0 < 10.0:
                rclpy.spin_once(node, timeout_sec=0.05)
            if not send_future.done() or send_future.result() is None:
                print(f'[navtest] goal {i}: FAIL send_goal timeout')
                results.append({'goal': [gx, gy], 'ok': False, 'why': 'send_timeout'})
                ok_all = False
                continue
            handle = send_future.result()
            if not handle.accepted:
                print(f'[navtest] goal {i}: FAIL rejected')
                results.append({'goal': [gx, gy], 'ok': False, 'why': 'rejected'})
                ok_all = False
                continue

            res_future = handle.get_result_async()
            while not res_future.done() and time.monotonic() - t0 < GOAL_TIMEOUT:
                rclpy.spin_once(node, timeout_sec=0.1)
            elapsed = time.monotonic() - t0
            if not res_future.done():
                handle.cancel_goal_async()
                print(f'[navtest] goal {i} ({gx},{gy}): FAIL timeout {elapsed:.1f}s')
                results.append({'goal': [gx, gy], 'ok': False, 'why': 'timeout'})
                ok_all = False
                continue

            status = res_future.result().status
            # 等 TF 跟上最新姿态
            spin_for(node, 0.5)
            pose = node.pose_in_map()
            if pose is None:
                print(f'[navtest] goal {i}: FAIL no TF pose')
                results.append({'goal': [gx, gy], 'ok': False, 'why': 'no_tf'})
                ok_all = False
                continue
            perr = math.hypot(pose[0] - gx, pose[1] - gy)
            yerr = abs(yaw_diff(pose[2], gyaw))
            done = (status == 4)  # action_msgs/msg/GoalStatus.STATUS_SUCCEEDED
            ok = done and perr <= POS_TOL and yerr <= YAW_TOL
            ok_all = ok_all and ok
            entry = {
                'goal': [gx, gy, gyaw],
                'start': [round(v, 3) for v in start] if start else None,
                'end': [round(pose[0], 3), round(pose[1], 3), round(pose[2], 3)],
                'status': int(status),
                'elapsed_s': round(elapsed, 2),
                'pos_err_m': round(perr, 3),
                'yaw_err_rad': round(yerr, 3),
                'ok': bool(ok),
            }
            results.append(entry)
            print(f"[navtest] goal {i} ({gx},{gy}): "
                  f"{'PASS' if ok else 'FAIL'} status={status} "
                  f"pos_err={perr:.3f}m yaw_err={yerr:.3f}rad "
                  f"time={elapsed:.1f}s")

        out = {
            'ok': bool(ok_all),
            'ros_domain_id': os.environ.get('ROS_DOMAIN_ID'),
            'goals': results,
            'map': ({'width': node.map.info.width,
                     'height': node.map.info.height,
                     'resolution': node.map.info.resolution}
                    if node.map is not None else None),
        }
        with open(RESULT_JSON, 'w') as f:
            json.dump(out, f, indent=2, ensure_ascii=False)
        print(f"[navtest] {'PASS' if ok_all else 'FAIL'} "
              f"(log: {LAUNCH_LOG}, result: {RESULT_JSON})")
        return 0 if ok_all else 1
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()
        logf.close()
        kill_stale()
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    sys.exit(main())
