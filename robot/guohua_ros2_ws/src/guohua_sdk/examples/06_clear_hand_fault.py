#!/usr/bin/env python3
"""清除灵巧手锁存故障；活跃堵转时 cleared=false（接口不会谎报成功）。

    python3 06_clear_hand_fault.py --side id2
"""
import argparse

import rclpy
from rclpy.node import Node

from guohua_msgs.srv import HandClearError


class Clearer(Node):
    def __init__(self):
        super().__init__('guohua_example_hand_clear')
        self.client = self.create_client(HandClearError, '/guohua/hand/clear_error')


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--side', default='id2', choices=['id1', 'id2'])
    args = parser.parse_args()

    rclpy.init()
    node = Clearer()
    try:
        if not node.client.wait_for_service(timeout_sec=10.0):
            print('/guohua/hand/clear_error 不可用')
            return
        request = HandClearError.Request()
        request.side = args.side
        future = node.client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=60.0)
        response = future.result()
        if response is None:
            print('调用超时')
            return
        print(f'success={response.success} cleared={response.cleared}')
        print(f'message={response.message}')
        if not response.cleared:
            print('故障仍存在：运动路径会重新读取标志，真实存在的故障会在下次尝试时再次锁存')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
