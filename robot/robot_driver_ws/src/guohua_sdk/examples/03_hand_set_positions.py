#!/usr/bin/env python3
"""绝对位置控制（厂商单位 0..1153，绝不是角度）。

    python3 03_hand_set_positions.py --side id1 --positions 150 0 0 0 0 0 --return

依赖 bridge 的 hand_{side}_set_positions 具名接口。ID2 电机2 实测在约 96~98 处卡阻，
给它下发超过 ~90 的值会触发堵转并封锁该侧全部运动。
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Header

from guohua_msgs.msg import HandCommand, HandSideState


class HandSetter(Node):
    def __init__(self, side: str):
        super().__init__('guohua_example_hand_set')
        self.side = side
        self.publisher = self.create_publisher(HandCommand, f'/guohua/hand/{side}/command', 10)
        self.state = None
        self.create_subscription(HandSideState, f'/guohua/hand/{side}/state', self._on_state, 10)

    def _on_state(self, msg: HandSideState) -> None:
        self.state = msg

    def wait_for_state(self, timeout: float = 10.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.state is not None and self.state.online:
                return True
        return False

    def send(self, positions: list[int]) -> None:
        msg = HandCommand()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.control_mode = HandCommand.POSITION_CONTROL
        msg.data = [int(v) for v in positions]
        msg.max_delta = 5
        msg.query_only = False
        self.publisher.publish(msg)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--side', default='id1', choices=['id1', 'id2'])
    parser.add_argument('--positions', type=int, nargs=6, required=True)
    parser.add_argument('--return', dest='return_zero', action='store_true')
    args = parser.parse_args()

    rclpy.init()
    node = HandSetter(args.side)
    try:
        if not node.wait_for_state():
            print(f'{args.side} 状态不可用（离线或 SDK 节点未启动）')
            sys.exit(1)
        before = list(node.state.positions)
        limits = list(node.state.position_limit)
        print(f'{args.side} 当前={before}  上报量程={limits}')
        over = [i for i, (v, lim) in enumerate(zip(args.positions, limits)) if v > lim]
        if over:
            print(f'拒绝：电机 {over} 的目标超过上报量程')
            sys.exit(1)
        print(f'下发绝对位置 {args.positions}（厂商单位）')
        node.send(args.positions)
        time.sleep(9.0)
        rclpy.spin_once(node, timeout_sec=1.0)
        if node.state:
            print(f'结果位置={list(node.state.positions)} 堵转={list(node.state.stall)}')
        if args.return_zero:
            node.send([0] * 6)
            time.sleep(9.0)
            rclpy.spin_once(node, timeout_sec=1.0)
            if node.state:
                print(f'回零后={list(node.state.positions)}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
