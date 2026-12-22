"""B06 ROS facade: every motion goes through bridge, with concurrent feedback.

POSITION remains an absolute controller target. RELATIVE sends one six-axis
request to bridge, never a loop of single-finger writes. Zero is not calibrated
here. STOP is a side-specific hand stop and does not issue arm/base commands.
"""
from __future__ import annotations
import json
import secrets
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Header, String
from guohua_msgs.msg import HandCommand, HandSideState, HandState
from guohua_msgs.srv import HandClearError, HandPrepare, HandStop, HandConfigure
from .bridge_client import BridgeClient, BridgeError

SIDES = ('id1', 'id2')


class HandNode(Node):
    def __init__(self):
        super().__init__('guohua_hand_node')
        for name, value in (('bridge_base', 'http://127.0.0.1:8765'),
                            ('bridge_key', '~/.config/robot-agent/guohua-bridge.key'),
                            ('robot_id', 'guohua_01'), ('declaration_id', 'ros2-sdk'),
                            ('state_period_sec', .5), ('publish_state', True)):
            self.declare_parameter(name, value)
        self.bridge = BridgeClient(self.get_parameter('bridge_base').value,
                                   self.get_parameter('bridge_key').value,
                                   self.get_parameter('robot_id').value)
        self.declaration_id = self.get_parameter('declaration_id').value
        self.command_group = ReentrantCallbackGroup()
        self.service_group = ReentrantCallbackGroup()
        self.state_group = MutuallyExclusiveCallbackGroup()
        self.command_lock = threading.Lock()
        self.accept_commands = False
        self.state_publish_lock = threading.Lock()
        self.generation_lock = threading.Lock()
        self.stop_generations = {side: 0 for side in SIDES}
        self.state_pub = self.create_publisher(HandState, '/guohua/hand/state', 10)
        self.side_pubs = {s: self.create_publisher(HandSideState, f'/guohua/hand/{s}/state', 10) for s in SIDES}
        self.result_pubs = {s: self.create_publisher(String, f'/guohua/hand/{s}/result', 10) for s in SIDES}
        self.diagnostic_pubs = {s: self.create_publisher(String, f'/guohua/hand/{s}/diagnostics', 10) for s in SIDES}
        self.command_subscriptions = [self.create_subscription(HandCommand, f'/guohua/hand/{side}/command',
                              lambda msg, side=side: self._on_command(msg, (side,)), 10,
                              callback_group=self.command_group) for side in SIDES]
        self.command_subscriptions.append(self.create_subscription(HandCommand, '/guohua/hand/command',
                                  lambda msg: self._on_command(msg, SIDES), 10,
                                  callback_group=self.command_group))
        self.create_service(HandConfigure, '/guohua/hand/configure', self._on_configure, callback_group=self.service_group)
        self.create_service(HandPrepare, '/guohua/hand/prepare', self._on_prepare, callback_group=self.service_group)
        self.create_service(HandClearError, '/guohua/hand/clear_error', self._on_clear_error, callback_group=self.service_group)
        self.create_service(HandStop, '/guohua/hand/stop', self._on_stop, callback_group=self.service_group)
        if self.get_parameter('publish_state').value:
            period = float(self.get_parameter('state_period_sec').value)
            if not .2 <= period <= 10:
                raise ValueError('state_period_sec must be 0.2..10')
            self.create_timer(period, self._publish_state, callback_group=self.state_group)
        self.get_logger().info('B06 factory hand v3 ready: POSITION=0, RELATIVE=1, STOP=2; zero is controller-defined')

    def _side_state(self, side):
        msg = HandSideState()
        msg.header = Header(); msg.header.stamp = self.get_clock().now().to_msg()
        msg.device = side
        try:
            frame = self.bridge.hand_state(side)
            stamp = frame['received_at']
            msg.header.stamp.sec = int(stamp)
            msg.header.stamp.nanosec = int((stamp - int(stamp)) * 1e9)
            msg.positions = [int(x) for x in frame['values']]
            msg.joint_angles_deg = [float(x) for x in frame['joint_angles_deg']]
            msg.speeds_rpm = [int(x) for x in frame['motor_speed']]
            msg.currents_ma = [int(x) for x in frame['motor_current_ma']]
            msg.voltage = float(frame['voltage_v'])
            for field in ('stall', 'hall_fault', 'phase_fault', 'current_sample_fault'):
                setattr(msg, field, [int(x) for x in frame['fault_flags'][field]])
            msg.position_limit = [int(x) for x in frame['position_limit']]
            msg.joint_angle_limit = [float(x) for x in frame['joint_angle_limit']]
            msg.online = True
            self.diagnostic_pubs[side].publish(String(data=json.dumps(frame, ensure_ascii=False)))
        except Exception as exc:
            msg.online = False; msg.last_error = str(exc)
        return msg

    def _publish_state(self):
        if not self.state_publish_lock.acquire(blocking=False):
            return
        try:
            state = HandState()
            state.header = Header(); state.header.stamp = self.get_clock().now().to_msg()
            hands = []
            for side in SIDES:
                row = self._side_state(side)
                self.side_pubs[side].publish(row); hands.append(row)
            state.hands = hands
            self.state_pub.publish(state)
        finally:
            self.state_publish_lock.release()

    def _report(self, side, result):
        self.result_pubs[side].publish(String(data=json.dumps(result, ensure_ascii=False)))
        data = result.get('data') or {}
        stop = data.get('stop') or {}
        text = (f"{side}: {result.get('message')}；目标={data.get('target_positions')} "
                f"停止位置={stop.get('position')} 残差={data.get('final_residual')} "
                f"增量轮数={data.get('increment_rounds')}，故障轴(从1数)={data.get('fault_axes', {})}")
        if data.get('vendor_acknowledged'):
            self.get_logger().info(f"{side}: 控制板已接收；目标={data.get('target_positions')} "
                                   f"增量={data.get('applied_deltas')}；尚未验证到位，未自动停止")
        elif result.get('completed'):
            self.get_logger().info(text)
        else:
            failure = data.get('failure_snapshot') or {}
            text += (f"；异常时速度={failure.get('motor_speed')} "
                     f"电流mA={failure.get('motor_current_ma')} "
                     f"未命令轴活动={data.get('uncommanded_activity', [])[-6:]}")
            self.get_logger().warn(text)

    def _failed(self, side, exc):
        result = {'success': False, 'accepted': False, 'completed': False,
                  'message': str(exc), 'data': {'device': side, 'execution_confirmed': False}}
        self._report(side, result)
        return result

    def _stop(self, side):
        if side not in (*SIDES, 'both'):
            raise ValueError('side must be id1, id2 or both')
        sides = SIDES if side == 'both' else (side,)
        with self.generation_lock:
            for name in sides:
                self.stop_generations[name] += 1
        result = self.bridge.hand_stop(
            side, 'ros2.hand_stop.' + secrets.token_hex(12))
        for name in sides:
            self._report(name, result)
        return result

    def _on_command(self, msg, sides):
        if msg.query_only:
            self._publish_state(); return
        if msg.control_mode == HandCommand.STOP:
            try:
                self._stop('both' if len(sides) == 2 else sides[0])
            except Exception as exc:
                for side in sides:
                    self._failed(side, exc)
            return
        if not self.accept_commands:
            for side in sides:
                self._failed(side, RuntimeError('HAND_NODE_INITIALIZING_OR_DUPLICATE'))
            return
        values = [int(x) for x in msg.data]
        if len(values) != 6 * len(sides):
            self.get_logger().error(f'hand command requires {6 * len(sides)} values'); return
        if msg.control_mode not in (HandCommand.POSITION_CONTROL, HandCommand.RELATIVE_CONTROL):
            self.get_logger().error('control_mode must be 0, 1 or 2'); return
        if not self.command_lock.acquire(blocking=False):
            for side in sides:
                self._failed(side, RuntimeError('ROBOT_BUSY: hand command active; new command rejected'))
            return
        with self.generation_lock:
            generations = dict(self.stop_generations)
        try:
            for index, side in enumerate(sides):
                with self.generation_lock:
                    if self.stop_generations[side] != generations[side]:
                        self._failed(side, RuntimeError('HAND_STOP_GENERATION_CHANGED')); break
                data = values[index * 6:(index + 1) * 6]
                if msg.control_mode == HandCommand.POSITION_CONTROL:
                    interface, request = f'hand_{side}_set_positions', {'positions': data}
                else:
                    interface, request = f'hand_{side}_relative', {'deltas': data, 'max_delta': int(msg.max_delta)}
                try:
                    result = self.bridge.command(interface, request, self.declaration_id)
                    self._report(side, result)
                    if not result.get('completed'):
                        break
                except Exception as exc:
                    self._failed(side, exc); break
        finally:
            self.command_lock.release()
            self._publish_state()

    def _service(self, request, response, action):
        if not self.accept_commands:
            response.success = False; response.message = 'HAND_NODE_INITIALIZING_OR_DUPLICATE'; return response
        if request.side not in SIDES:
            response.success = False; response.message = 'side must be id1 or id2'; return response
        if not self.command_lock.acquire(blocking=False):
            response.success = False; response.message = 'ROBOT_BUSY: hand command active'; return response
        try:
            suffix = 'prepare_psc' if action == 'prepare' and request.position_mode else action
            result = self.bridge.command(f'hand_{request.side}_{suffix}', {}, self.declaration_id)
            data = result.get('data') or {}
            response.success = result.get('completed') is True
            response.message = str(result.get('message', ''))
            if action == 'clear_error':
                response.cleared = bool(data.get('cleared'))
            else:
                response.speed_readback_confirmed = bool(data.get('speed_readback_confirmed'))
                response.position_mode_confirmed = bool(data.get('position_mode_readback_confirmed'))
            self._report(request.side, result)
        except Exception as exc:
            response.success = False; response.message = str(exc)
        finally:
            self.command_lock.release()
        return response


    def _on_configure(self, request, response):
        if not self.accept_commands or request.side not in SIDES:
            response.success = False
            response.message = 'HAND_NODE_INITIALIZING_OR_INVALID_SIDE'
            return response
        if not self.command_lock.acquire(blocking=False):
            response.success = False
            response.message = 'ROBOT_BUSY: hand command active'
            return response
        try:
            fields = {}
            if request.current_limits:
                fields['current_limits'] = [int(x) for x in request.current_limits]
            if request.speed_limits:
                fields['speed_limits'] = [int(x) for x in request.speed_limits]
            if fields:
                result = self.bridge.command(f'hand_{request.side}_configure', fields, self.declaration_id)
                actual = (result.get('data') or {}).get('configuration') or {}
                response.success = result.get('completed') is True
                response.message = str(result.get('message', ''))
                self._report(request.side, result)
            else:
                actual = self.bridge.hand_configuration(request.side)
                response.success = True
                response.message = 'HAND_CONFIGURATION_READ_ONLY'
            response.current_limits = actual.get('current_limits', [])
            response.speed_limits = actual.get('speed_limits', [])
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        finally:
            self.command_lock.release()
        return response

    def _on_prepare(self, request, response):
        return self._service(request, response, 'prepare')

    def _on_clear_error(self, request, response):
        return self._service(request, response, 'clear_error')

    def _on_stop(self, request, response):
        try:
            result = self._stop(request.side)
            response.stop_confirmed = bool((result.get('data') or {}).get('stop_confirmed'))
            response.success = result.get('success') is True
            response.message = str(result.get('message', ''))
        except Exception as exc:
            response.success = False; response.stop_confirmed = False; response.message = str(exc)
        return response


def main():
    rclpy.init()
    node = HandNode()
    # Discover duplicate facade nodes before accepting any operator command.
    for _ in range(5):
        rclpy.spin_once(node, timeout_sec=.1)
    if node.get_node_names().count('guohua_hand_node') > 1:
        node.get_logger().error('Another guohua_hand_node is running; stop the old SDK launch before launching again')
        node.destroy_node(); rclpy.shutdown(); return
    node.accept_commands = True
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown(); node.destroy_node(); rclpy.shutdown()
