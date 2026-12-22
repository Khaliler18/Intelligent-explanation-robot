"""机械臂 ROS2 节点：/guohua/arm/* 话题与服务 -> bridge 组件命令。

ArmTargetPoses 里的绝对角度会被分解成多次受 ±max_joint_step_deg 限制的 jog，
逐次读取反馈直到进入容差 —— 因为 bridge 的具名运动接口正是有界单关节步进。
"""
from __future__ import annotations

import threading
import time
import math

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Header

from guohua_msgs.msg import ArmStatus, ArmTargetPoses
from guohua_msgs.srv import ArmReady, ArmStop, ChangeArmCtrlMode

from .bridge_client import BridgeClient, BridgeError

ARMS = ('left', 'right')


class ArmNode(Node):
    def __init__(self) -> None:
        super().__init__('guohua_arm_node')
        self.declare_parameter('bridge_base', 'http://127.0.0.1:8765')
        self.declare_parameter('bridge_key', '~/.config/robot-agent/guohua-bridge.key')
        self.declare_parameter('robot_id', 'guohua_01')
        self.declare_parameter('declaration_id', 'ros2-sdk')
        self.declare_parameter('state_period_sec', 1.0)
        self.declare_parameter('default_tolerance_deg', 0.2)
        self.declare_parameter('max_step_deg', 1.5)   # 留余量：等于上限会因微小漂移被 STEP_LIMIT 拒
        self.declare_parameter('max_steps_per_joint', 40)
        # 控制器实测最小可执行步长在 0.25°~1.3° 之间（未精确标定）。比它更小的修正指令
        # 会被控制器忽略、被 bridge 判为 TIMEOUT。若残差已经小于这个下限，就不再尝试
        # 修正，按"可接受停止"收尾，而不是把整次运动判为失败。
        self.declare_parameter('min_executable_step_deg', 0.4)

        self.bridge = BridgeClient(self.get_parameter('bridge_base').value,
                                   self.get_parameter('bridge_key').value,
                                   self.get_parameter('robot_id').value)
        self.declaration_id = self.get_parameter('declaration_id').value
        self.tolerance = float(self.get_parameter('default_tolerance_deg').value)
        self.max_step = float(self.get_parameter('max_step_deg').value)
        self.max_steps = int(self.get_parameter('max_steps_per_joint').value)
        self.min_executable = float(self.get_parameter('min_executable_step_deg').value)
        self.ready = False
        self._busy = threading.Lock()

        self.joint_pub = self.create_publisher(JointState, '/guohua/arm/joint_states', 10)
        self.status_pub = self.create_publisher(ArmStatus, '/guohua/arm/status', 10)
        self.create_subscription(ArmTargetPoses, '/guohua/arm/target_poses', self._on_targets, 10)
        self.create_service(ArmReady, '/guohua/arm/ready', self._on_ready)
        self.create_service(ArmStop, '/guohua/arm/stop', self._on_stop)
        self.create_service(ChangeArmCtrlMode, '/guohua/arm/change_ctrl_mode', self._on_mode)
        self.create_timer(float(self.get_parameter('state_period_sec').value), self._publish_state)
        self.get_logger().info('guohua arm node ready: /guohua/arm/{joint_states,status,target_poses,ready,stop,change_ctrl_mode}')

    # ------------------------------------------------------------------ helpers
    def _arm_state(self, arm: str) -> dict:
        return self.bridge.read(f'{arm}_arm_state')

    def _publish_state(self) -> None:
        joints = JointState()
        joints.header = Header()
        joints.header.stamp = self.get_clock().now().to_msg()
        names: list[str] = []
        positions: list[float] = []
        status = ArmStatus()
        status.header = joints.header
        try:
            for arm in ARMS:
                state = self._arm_state(arm)
                names.extend(state['joint_names'])
                # sensor_msgs/JointState uses radians; the Bridge keeps vendor degrees.
                positions.extend(math.radians(float(v)) for v in state['positions_deg'])
                if arm == 'right':
                    status.alarms = [str(a) for a in state.get('alarms', [])]
                    status.motion_state = int(state.get('motion_state', 0))
                    status.servo_enabled = bool(state.get('servo_enabled'))
                    status.servo_enabled_reported = bool(state.get('servo_enabled_reported', False))
                    status.config_sha256 = str(state.get('config_sha256', ''))
            controller = self.bridge.read('controller_bus_config')['controller_diagnostics']
            status.linked = bool(controller['getLinkStatus']['raw'])
            status.servo_op = bool(controller['servoIsOpOrNot']['raw'])
            status.soft_estop_normal = all(bool(v) for v in controller['getRobotSoftEmergencyStopStatus']['raw'])
            status.speed_percent = float(controller['getGlobalSpeed']['raw'])
            # 真实的运动闸在 bridge 里（motion_enabled = 已执行过 controller_ready）。
            # 用本地标志会把「通过 HTTP 跑过就绪」显示成未就绪，故读 bridge 状态。
            status.ready = bool(self.bridge.health(refresh=True).get('motion_enabled'))
        except Exception as exc:  # noqa: BLE001 - offline is a normal state here
            status.alarms = [str(exc)]
        joints.name = names
        joints.position = positions
        self.joint_pub.publish(joints)
        self.status_pub.publish(status)

    # ------------------------------------------------------------------ commands
    def _on_targets(self, msg: ArmTargetPoses) -> None:
        if not self._busy.acquire(blocking=False):
            self.get_logger().warn('上一组 target_poses 仍在执行，忽略本次')
            return
        try:
            self._execute_targets(msg)
        finally:
            self._busy.release()

    def _execute_targets(self, msg: ArmTargetPoses) -> None:
        values = [float(v) for v in msg.values]
        requested = [str(n) for n in msg.joint_names]
        tolerance = float(msg.tolerance_deg) or self.tolerance
        current = {}
        for arm in ARMS:
            state = self._arm_state(arm)
            for name, position in zip(state['joint_names'], state['positions_deg']):
                current[name] = float(position)
        if not requested:
            requested = list(current)
        if not values:
            self.get_logger().error('target_poses.values 为空')
            return
        if len(values) % len(requested) != 0:
            self.get_logger().error(
                f'values 长度 {len(values)} 不是关节数 {len(requested)} 的整数倍')
            return
        groups = [values[i:i + len(requested)] for i in range(0, len(values), len(requested))]
        times = [float(t) for t in msg.times]
        for index, group in enumerate(groups):
            budget = times[index] if index < len(times) and times[index] > 0 else None
            self._drive_to(dict(zip(requested, group)), current, tolerance, budget)
            current = {**current, **dict(zip(requested, group))}
        self._publish_state()

    def _drive_to(self, targets: dict[str, float], current: dict[str, float],
                  tolerance: float, budget_sec: float | None) -> bool:
        """逐关节分步逼近。每一步都重新读反馈，失败即停并按实际位置报告。"""
        deadline = time.monotonic() + budget_sec if budget_sec else None
        ok = True
        for name, target in targets.items():
            if name not in current:
                self.get_logger().error(f'未知关节 {name}，跳过')
                ok = False
                continue
            for _ in range(self.max_steps):
                measured = current[name]
                error = target - measured
                if abs(error) <= tolerance:
                    break
                if abs(error) < self.min_executable:
                    # 剩下的偏差控制器执行不了（实测最小步长 0.25°~1.3°）。
                    # 硬发下去只会换来 bridge 的 TIMEOUT，并让整次运动被判失败。
                    self.get_logger().warn(
                        f'{name} 残差 {error:+.3f}° 小于控制器最小可执行步长 '
                        f'{self.min_executable}°，按可接受停止（不报失败）')
                    break
                if deadline and time.monotonic() > deadline:
                    self.get_logger().warn(f'{name} 在给定时间内未到位（误差 {error:+.3f}°）')
                    ok = False
                    break
                delta = max(-self.max_step, min(self.max_step, error))
                arm = 'left' if name.startswith('left') else 'right'
                try:
                    result = self.bridge.command(f'{arm}_arm_jog',
                                                 {'joint_name': name, 'delta_deg': round(delta, 3)},
                                                 self.declaration_id)
                except BridgeError as exc:
                    self.get_logger().error(f'{name} jog 被拒：{exc.code}: {exc.detail}')
                    ok = False
                    break
                measured = self._joint_position(name)
                if measured is None:
                    ok = False
                    break
                current[name] = measured
                if result.get('completed') is not True:
                    self.get_logger().warn(f'{name} 未确认到位：{result.get("message")}')
            else:
                self.get_logger().warn(f'{name} 超过最大步数 {self.max_steps}')
                ok = False
        return ok

    def _joint_position(self, joint: str):
        arm = 'left' if joint.startswith('left') else 'right'
        try:
            state = self._arm_state(arm)
            return float(state['positions_deg'][state['joint_names'].index(joint)])
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'读取 {joint} 反馈失败：{exc}')
            return None

    # ------------------------------------------------------------------ services
    def _on_ready(self, request, response):
        try:
            result = self.bridge.command('controller_ready', {}, self.declaration_id)
        except BridgeError as exc:
            response.success, response.trajectory_sent = False, False
            response.message = f'{exc.code}: {exc.detail}'
            return response
        data = result.get('data', {})
        response.success = result.get('completed') is True
        response.trajectory_sent = bool(data.get('trajectory_sent'))
        response.message = str(result.get('message', ''))
        response.steps = [str(s) for s in (data.get('steps') or data.get('acknowledged_steps') or [])]
        response.alarms = [str(a) for a in (data.get('alarms') or [])]
        self.ready = response.success
        return response

    def _on_stop(self, request, response):
        try:
            result = self.bridge.stop(request.arm or 'both')
        except BridgeError as exc:
            response.success, response.stop_confirmed = False, False
            response.message = f'{exc.code}: {exc.detail}'
            return response
        response.success = bool(result.get('success'))
        data = result.get('data', {}) or {}
        response.stop_confirmed = bool(data.get('stop_confirmed', result.get('completed')))
        response.message = str(result.get('message', ''))
        return response

    def _on_mode(self, request, response):
        if int(request.control_mode) == ChangeArmCtrlMode.Request.READY:
            inner = ArmReady.Request()
            raised = ArmReady.Response()
            self._on_ready(inner, raised)
            response.result, response.message = raised.success, raised.message
        elif int(request.control_mode) == ChangeArmCtrlMode.Request.LOCKED:
            self.bridge.stop('both', 'control mode -> LOCKED')
            self.ready = False
            response.result, response.message = True, 'stopped; motion gate now closed until ready'
        else:
            response.result, response.message = False, f'unknown control_mode {request.control_mode}'
        return response


def main() -> None:
    rclpy.init()
    node = ArmNode()
    # 必须多线程：单线程 spin 时 _on_targets 里的分步 jog 会阻塞整条执行器，
    # /guohua/arm/joint_states 与 /guohua/arm/status 在运动期间会整段静默，
    # 外部消费者（包括示例脚本）会误判成"没动"。
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
