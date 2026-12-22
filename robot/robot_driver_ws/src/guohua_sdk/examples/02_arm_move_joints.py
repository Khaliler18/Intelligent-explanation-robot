#!/usr/bin/env python3
"""在指定时间内把一个（或两个）关节移动 delta 度，再回到原位。

    python3 02_arm_move_joints.py --joint right_joint_1 --delta 1.5 --seconds 6

绝对角会被 arm_node 分解为受 ±max_step_deg（默认 1.5°）限制的多次 jog，
每一步都重新读反馈，因此不会因单步过大被 bridge 的 STEP_LIMIT 拒绝。
"""
import argparse
import math
import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Header

from guohua_msgs.msg import ArmTargetPoses


class Mover(Node):
    def __init__(self):
        super().__init__('guohua_example_arm_move')
        self.publisher = self.create_publisher(ArmTargetPoses, '/guohua/arm/target_poses', 10)
        self.positions = {}
        self._lock = threading.Lock()
        self._stamp = 0.0
        self.create_subscription(JointState, '/guohua/arm/joint_states', self._on_joints, 10)

    def _on_joints(self, msg: JointState) -> None:
        with self._lock:
            # ArmTargetPoses remains in degrees, while JointState is radians.
            self.positions = {name: math.degrees(value)
                              for name, value in zip(msg.name, msg.position)}
            self._stamp = time.time()

    def snapshot(self, joint: str):
        with self._lock:
            return self.positions.get(joint), self._stamp

    def wait_for_state(self, timeout: float = 10.0) -> bool:
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self._lock:
                if self.positions:
                    return True
            time.sleep(0.1)
        return False

    def send(self, joint: str, target: float, seconds: float) -> None:
        msg = ArmTargetPoses()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.times = [seconds]
        msg.values = [target]
        msg.joint_names = [joint]
        msg.tolerance_deg = 0.2
        self.publisher.publish(msg)
        self.get_logger().info(f'已发布 {joint} -> {target:.3f}°（{seconds}s 内）')

    def watch(self, joint: str, origin: float, seconds: float) -> tuple[float, float, float]:
        """在 seconds 秒内持续采样，返回 (峰值, 收尾值)。

        必须由独立线程 spin：单线程 spin_once 会在执行 drive 回调时阻塞，
        期间采不到任何样本，测出来会假性显示"没动"。
        """
        peak = origin
        deadline = time.time() + seconds
        while time.time() < deadline:
            value, _ = self.snapshot(joint)
            if value is not None and abs(value - origin) > abs(peak - origin):
                peak = value
            time.sleep(0.05)
        value, stamp = self.snapshot(joint)
        age = time.time() - stamp if stamp else float('inf')
        return peak, (value if value is not None else float('nan')), age


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--joint', default='right_joint_1')
    parser.add_argument('--delta', type=float, default=1.5)
    parser.add_argument('--seconds', type=float, default=6.0)
    parser.add_argument('--no-return', action='store_true', help='不自动回原位')
    args = parser.parse_args()

    rclpy.init()
    node = Mover()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        if not node.wait_for_state():
            print('拿不到 /guohua/arm/joint_states（SDK 节点未启动？）')
            sys.exit(1)
        before, _ = node.snapshot(args.joint)
        if before is None:
            print(f'未知关节 {args.joint}；可用: {sorted(node.positions)}')
            sys.exit(1)
        target = before + args.delta
        print(f'{args.joint}: 当前 {before:.3f}° -> 目标 {target:.3f}°')
        node.send(args.joint, target, args.seconds)

        # +3s 给 arm_node 内部逐次 jog 收尾（budget 用完后它自己停）
        peak, arrived, age = node.watch(args.joint, before, args.seconds + 3.0)
        print(f'实测峰值 {peak:.3f}°（指令位移 {args.delta:+.3f}°，实际 {peak - before:+.3f}°）')
        print(f'停稳读数 {arrived:.3f}°（距目标 {arrived - target:+.3f}°，样本滞后 {age * 1000:.0f}ms）')

        if not args.no_return:
            node.send(args.joint, before, args.seconds)
            _, back, age = node.watch(args.joint, before, args.seconds + 3.0)
            print(f'回原位读数 {back:.3f}°（距起始 {back - before:+.3f}°，样本滞后 {age * 1000:.0f}ms）')
        print('说明：读数是 /guohua/arm/joint_states 的真实反馈。若样本滞后过大说明话题断了，'
              '此时不要相信这些数字。')
    finally:
        executor.shutdown()
        spinner.join(timeout=5.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
