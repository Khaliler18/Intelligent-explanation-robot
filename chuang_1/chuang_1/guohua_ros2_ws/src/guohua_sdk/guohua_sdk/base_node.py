"""ROS 2 bridge to bounded vendor-raw chassis CAN commands.

No /cmd_vel or odometry is exposed until raw units and chassis feedback are calibrated.

安全约定（与 README_BASE.md 一致）：
  * 只透传厂家原始数值，不做 m/s、rad/s、米 的换算
  * 响应里的 accepted / stop_frames_sent 只表示本机发送结果，
    不表示底盘执行、到位或已停稳（底盘从未返回运动反馈帧）
  * 超限或方向非法的请求一律拒绝并给出明确原因，不静默夹紧
"""
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from guohua_msgs.srv import (BaseMoveRaw, BaseStop, BaseDrive,
                             BaseQueryOdometry, BaseQueryStatus)
from .bridge_client import BridgeClient

# 厂家原始数值的文档上限；已实测确认运动的数值是 48，100 / 50 未做物理验收
LINEAR_RAW_MAX = 100
ANGULAR_RAW_MAX = 50
DURATION_MS_MIN = 1
DURATION_MS_MAX = 1000
LIGHT_BITS_MAX = 15

LINEAR_DIRECTIONS = ('forward', 'backward')
ANGULAR_DIRECTIONS = ('left', 'right')


def _check_range(name, value, low, high):
    """返回错误描述；合法时返回 None。不夹紧、不猜测。"""
    if not (low <= value <= high):
        return f'{name}={value} 超出允许范围 {low}..{high}'
    return None


def _check_choice(name, value, allowed):
    """校验枚举取值；合法时返回 None。"""
    if value not in allowed:
        return f'{name}={value!r} 不是允许的取值 {"/".join(allowed)}'
    return None


class BaseNode(Node):
    def __init__(self):
        super().__init__('guohua_base_node')
        self.declare_parameter('bridge_base', 'http://127.0.0.1:8765')
        self.declare_parameter('bridge_key', '~/.config/robot-agent/guohua-bridge.key')
        self.bridge = BridgeClient(self.get_parameter('bridge_base').value,
                                   self.get_parameter('bridge_key').value)
        callbacks = ReentrantCallbackGroup()
        self.create_service(BaseMoveRaw, '/guohua/base/move_raw', self.move,
                            callback_group=callbacks)
        self.create_service(BaseStop, '/guohua/base/stop', self.stop,
                            callback_group=callbacks)
        self.create_service(BaseDrive, '/guohua/base/drive', self.drive,
                            callback_group=callbacks)
        self.create_service(BaseQueryOdometry, '/guohua/base/query_odometry', self.query_odometry,
                            callback_group=callbacks)
        self.create_service(BaseQueryStatus, '/guohua/base/query_status', self.query_status,
                            callback_group=callbacks)

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _validate_motion(linear, angular, duration_ms, light_bits=None):
        """集中校验；返回错误列表，空列表表示通过。"""
        problems = []
        for item in (_check_range('linear_raw', linear, 0, LINEAR_RAW_MAX),
                     _check_range('angular_raw', angular, 0, ANGULAR_RAW_MAX),
                     _check_range('duration_ms', duration_ms,
                                  DURATION_MS_MIN, DURATION_MS_MAX)):
            if item:
                problems.append(item)
        if light_bits is not None:
            item = _check_range('light_bits', light_bits, 0, LIGHT_BITS_MAX)
            if item:
                problems.append(item)
        return problems

    def _reject(self, response, problems):
        """统一拒绝路径：明确告知原因，且不伪装成已发送。"""
        message = '拒绝执行：' + '；'.join(problems)
        response.message = message
        if hasattr(response, 'accepted'):
            response.accepted = False
        if hasattr(response, 'stop_frames_sent'):
            response.stop_frames_sent = False
        self.get_logger().warn(message)
        return response

    # ------------------------------------------------------------------ services
    def drive(self, request, response):
        try:
            problems = self._validate_motion(
                int(request.linear_raw), int(request.angular_raw),
                int(request.duration_ms), int(request.light_bits))
            for item in (_check_choice('linear_direction', request.linear_direction,
                                       LINEAR_DIRECTIONS),
                         _check_choice('angular_direction', request.angular_direction,
                                       ANGULAR_DIRECTIONS)):
                if item:
                    problems.append(item)
            if problems:
                return self._reject(response, problems)

            result = self.bridge.command('base_drive', {
                'linear_direction': request.linear_direction,
                'linear_raw': int(request.linear_raw),
                'angular_direction': request.angular_direction,
                'angular_raw': int(request.angular_raw),
                'light_bits': int(request.light_bits),
                'duration_ms': int(request.duration_ms)})
            data = result.get('data', {})
            response.accepted = bool(result.get('accepted'))
            response.stop_frames_sent = bool(data.get('stop_frames_sent'))
            response.frame_hex = str(data.get('payload_hex', ''))
            response.message = str(result.get('message', ''))
        except Exception as exc:
            response.accepted = False
            response.stop_frames_sent = False
            response.message = str(exc)
            self.get_logger().error(response.message)
        return response

    def move(self, request, response):
        try:
            problems = self._validate_motion(
                int(request.linear_raw), int(request.angular_raw),
                int(request.duration_ms))
            if problems:
                return self._reject(response, problems)

            result = self.bridge.command('base_velocity', {
                'linear_raw': int(request.linear_raw),
                'angular_raw': int(request.angular_raw),
                'duration_ms': int(request.duration_ms)})
            response.accepted = bool(result.get('accepted'))
            response.stop_frames_sent = bool(result.get('data', {}).get('stop_frames_sent'))
            response.message = str(result.get('message', ''))
        except Exception as exc:
            response.accepted = False
            response.stop_frames_sent = False
            response.message = str(exc)
            self.get_logger().error(response.message)
        return response

    def stop(self, request, response):
        try:
            result = self.bridge.base_stop()
            response.stop_frames_sent = bool(result.get('stop_frames_sent'))
            response.message = str(result)
        except Exception as exc:
            response.stop_frames_sent = False
            response.message = str(exc)
            self.get_logger().error(response.message)
        return response

    def query_odometry(self, request, response):
        try:
            result = self.bridge.read('base_odometry_query')
            response.complete = bool(result.get('complete'))
            if response.complete:
                values = result['values']
                response.x = float(values['x'])
                response.y = float(values['y'])
                response.heading = float(values['heading'])
                response.linear_speed = float(values['linear_speed'])
                response.angular_speed = float(values['angular_speed'])
            response.units_verified = False
            response.message = (result.get('encoding_note', '') if response.complete else
                                '未收齐里程计回报，缺少 %d 条' % result.get('missing_count', 0))
        except Exception as exc:
            response.message = str(exc)
            self.get_logger().error(response.message)
        return response

    def query_status(self, request, response):
        try:
            result = self.bridge.read('base_status_query')
            response.received = bool(result.get('complete'))
            if response.received:
                values = result['values']
                response.battery_percent = float(values['battery_percent'])
                response.battery_valid = bool(values['battery_valid'])
                response.fault_code = int(values['fault_code'])
            response.message = (result.get('encoding_note', '') if response.received else
                                '未收到整机状态回报')
        except Exception as exc:
            response.message = str(exc)
            self.get_logger().error(response.message)
        return response


def main():
    rclpy.init()
    node = BaseNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
