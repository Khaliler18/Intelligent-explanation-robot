#!/usr/bin/env python3
"""调用 /guohua/arm/ready：清警 + 1% 速度 + 双臂使能，不发送轨迹。

    python3 01_arm_ready.py
"""
import sys

import rclpy
from rclpy.node import Node

from guohua_msgs.srv import ArmReady


class ReadyClient(Node):
    def __init__(self):
        super().__init__('guohua_example_arm_ready')
        self.client = self.create_client(ArmReady, '/guohua/arm/ready')

    def run(self) -> int:
        if not self.client.wait_for_service(timeout_sec=10.0):
            print('/guohua/arm/ready 不可用（SDK 节点未启动？）')
            return 1
        future = self.client.call_async(ArmReady.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=60.0)
        response = future.result()
        if response is None:
            print('调用超时')
            return 1
        print(f'success={response.success} trajectory_sent={response.trajectory_sent}')
        print(f'message={response.message}')
        print(f'steps={list(response.steps)}')
        if response.alarms:
            print('残留报警:')
            for alarm in response.alarms:
                print(f'  {alarm}')
        return 0 if response.success else 1


def main() -> None:
    rclpy.init()
    node = ReadyClient()
    try:
        raise SystemExit(node.run())
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
