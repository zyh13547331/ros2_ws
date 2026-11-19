#!/usr/bin/env python3
"""不经 ros2 CLI / daemon，直接用 rclpy 读写某个节点的参数。

为什么需要它：
  本机 ros2 daemon 起不来时（表现为 `ros2 daemon start` 报
  "Timed out waiting for daemon to become ready"），`ros2 param get/set`
  会挂到超时——实测 `--spin-time 30` 仍要 46s 且 exit=124。
  rclpy 直连 DDS 不经过 daemon，不受这个故障影响。

用法：
  python3 TOOLS/sp_param.py get confidence_threshold
  python3 TOOLS/sp_param.py set confidence_threshold 0.4 --node /cerberus_vision
  python3 TOOLS/sp_param.py get infer_interval --node /cerberus_vision --timeout 5

输出刻意与 `ros2 param get` 一致（"Boolean value is: True"），
便于脚本里 `awk '/value is:/{print $NF}'` 解析。

（历史：默认节点原为 /semantic_projection，该节点已随"商场导购"方向调整移除。）

退出码：0 成功；1 服务不可用/调用失败；2 参数不存在
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters


def _bool_param(text: str) -> ParameterValue:
    return ParameterValue(
        type=ParameterType.PARAMETER_BOOL,
        bool_value=text.strip().lower() in ('true', '1', 'yes', 'on'))


def parse_value(text: str) -> ParameterValue:
    """按字面量猜类型。够用于 ellipse_enabled 这类开关参数。"""
    low = text.strip().lower()
    if low in ('true', 'false'):
        return _bool_param(low)
    try:
        if any(c in text for c in '.eE'):
            return ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=float(text))
        return ParameterValue(
            type=ParameterType.PARAMETER_INTEGER, integer_value=int(text))
    except ValueError:
        return ParameterValue(
            type=ParameterType.PARAMETER_STRING, string_value=text)


def format_value(value: ParameterValue) -> str:
    """与 ros2 param get 的措辞保持一致，方便脚本用同一个 awk 规则解析。"""
    kind = value.type
    if kind == ParameterType.PARAMETER_BOOL:
        return 'Boolean value is: %s' % ('True' if value.bool_value else 'False')
    if kind == ParameterType.PARAMETER_INTEGER:
        return 'Integer value is: %d' % value.integer_value
    if kind == ParameterType.PARAMETER_DOUBLE:
        return 'Double value is: %g' % value.double_value
    if kind == ParameterType.PARAMETER_STRING:
        return 'String value is: %s' % value.string_value
    if kind == ParameterType.PARAMETER_BOOL_ARRAY:
        return 'Boolean array value is: [%s]' % ', '.join(
            'True' if b else 'False' for b in value.bool_array_value)
    return 'Parameter not set'


def _wait_ready(node: Node, client, timeout: float) -> bool:
    """边 spin 边等服务，避免 service_is_ready() 靠空转反复建 participant。"""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if client.service_is_ready():
            return True
        rclpy.spin_once(node, timeout_sec=0.2)
    return client.service_is_ready()


def main() -> int:
    parser = argparse.ArgumentParser(description='用 rclpy 读写节点参数（绕过 daemon）')
    parser.add_argument('action', choices=('get', 'set'))
    parser.add_argument('name', help='参数名，例如 confidence_threshold')
    parser.add_argument('value', nargs='?', help='set 时的目标值')
    parser.add_argument('--node', default='/cerberus_vision',
                        help='目标节点名，默认 /cerberus_vision')
    parser.add_argument('--timeout', type=float, default=30.0,
                        help='等待服务与结果的总超时（秒），默认 30')
    args = parser.parse_args()

    if args.action == 'set' and args.value is None:
        parser.error('set 需要提供 value')

    rclpy.init()
    node = Node('sp_param_cli')
    try:
        prefix = args.node.rstrip('/')
        if args.action == 'get':
            srv_name = prefix + '/get_parameters'
            client = node.create_client(GetParameters, srv_name)
        else:
            srv_name = prefix + '/set_parameters'
            client = node.create_client(SetParameters, srv_name)

        if not _wait_ready(node, client, args.timeout):
            names = sorted(node.get_node_names())
            print('[错误] %s 不可用（等了 %.0fs）' % (srv_name, args.timeout),
                  file=sys.stderr)
            print('       当前可见节点 %d 个：%s'
                  % (len(names), ', '.join(names[:8]) if names else '(空)'),
                  file=sys.stderr)
            print('       若节点数为 0，说明 DDS 发现也坏了，不是本工具的问题。',
                  file=sys.stderr)
            return 1

        if args.action == 'get':
            request = GetParameters.Request()
            request.names = [args.name]
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout)
            result = future.result()
            if result is None:
                print('[错误] get_parameters 调用超时', file=sys.stderr)
                return 1
            if not result.values:
                print('[错误] 响应为空', file=sys.stderr)
                return 1
            value = result.values[0]
            if value.type == ParameterType.PARAMETER_NOT_SET:
                print('[错误] 参数 %s 不存在' % args.name, file=sys.stderr)
                return 2
            print(format_value(value))
            return 0

        request = SetParameters.Request()
        request.parameters = [Parameter(name=args.name,
                                        value=parse_value(args.value))]
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout)
        result = future.result()
        if result is None or not result.results:
            print('[错误] set_parameters 调用失败', file=sys.stderr)
            return 1
        outcome = result.results[0]
        if not outcome.successful:
            print('[错误] 设置失败：%s' % outcome.reason, file=sys.stderr)
            return 1
        print('Set parameter successful')
        return 0
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:      # noqa: BLE001 - 已 shutdown 时忽略
            pass


if __name__ == '__main__':
    sys.exit(main())
