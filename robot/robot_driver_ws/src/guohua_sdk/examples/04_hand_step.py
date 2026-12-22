#!/usr/bin/env python3
"""相对步进（有界）。jog 上限 ±5，probe 上限 ±30。

    python3 04_hand_step.py --side id1 --motor 0 --delta 5
"""
import argparse
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Header

from guohua_msgs.msg import HandCommand, HandSideState


class Stepper(Node):
    def __init__(self, side: str):
        super().__init__('guohua_example_hand_step')
        self.publisher = self.create_publisher(HandCommand, f'/guohua/hand/{side}/command', 10)
        self.state = None
        self.create_subscription(HandSideState, f'/guohua/hand/{side}/state', self._on_state, 10)

    def _on_state(self, msg: HandSideState) -> None:
        self.state = msg

    def wait(self, timeout: float = 10.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.state is not None and self.state.online:
                return True
        return False

    def step(self, motor: int, delta: int, max_delta: int) -> None:
        msg = HandCommand()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.control_mode = HandCommand.RELATIVE_CONTROL
        msg.data = [delta if i == motor else 0 for i in range(6)]
        msg.max_delta = max_delta
        msg.query_only = False
        self.publisher.publish(msg)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--side', default='id1', choices=['id1', 'id2'])
    parser.add_argument('--motor', type=int, default=0)
    parser.add_argument('--delta', type=int, default=5)
    parser.add_argument('--max-delta', type=int, default=5, choices=[5, 30])
    args = parser.parse_args()

    rclpy.init()
    node = Stepper(args.side)
    try:
        if not node.wait():
            print(f'{args.side} 状态不可用')
            return
        print(f'{args.side} 当前={list(node.state.positions)}')
        print(f'电机{args.motor} 步进 {args.delta:+d}（上限 ±{args.max_delta}）')
        node.step(args.motor, args.delta, args.max_delta)
        time.sleep(6.0)
        rclpy.spin_once(node, timeout_sec=1.0)
        print(f'步进后={list(node.state.positions)} 堵转={list(node.state.stall)}')
        node.step(args.motor, -args.delta, args.max_delta)
        time.sleep(6.0)
        rclpy.spin_once(node, timeout_sec=1.0)
        print(f'回退后={list(node.state.positions)}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
