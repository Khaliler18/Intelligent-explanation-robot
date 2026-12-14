#!/usr/bin/env python3
"""打印三个部件的实时状态（只读）。

    python3 05_watch_status.py [--seconds 20]
"""
import argparse
import time

import rclpy
from rclpy.node import Node

from guohua_msgs.msg import ArmStatus, CameraStatus, HandSideState


class Watcher(Node):
    def __init__(self):
        super().__init__('guohua_example_watch')
        self.arm = None
        self.cameras = {}
        self.hands = {}
        self.create_subscription(ArmStatus, '/guohua/arm/status', self._on_arm, 10)
        self.create_subscription(CameraStatus, '/guohua/camera/rgb/status',
                                 lambda m: self.cameras.__setitem__('rgb', m), 10)
        self.create_subscription(CameraStatus, '/guohua/camera/depth/status',
                                 lambda m: self.cameras.__setitem__('depth', m), 10)
        for side in ('id1', 'id2'):
            self.create_subscription(HandSideState, f'/guohua/hand/{side}/state',
                                     lambda m, s=side: self.hands.__setitem__(s, m), 10)

    def _on_arm(self, msg: ArmStatus) -> None:
        self.arm = msg

    def dump(self) -> None:
        print('=' * 60)
        if self.arm:
            print(f'机械臂: linked={self.arm.linked} servo_op={self.arm.servo_op} '
                  f'servo_enabled={self.arm.servo_enabled} speed={self.arm.speed_percent} '
                  f'motion_state={self.arm.motion_state} ready={self.arm.ready} '
                  f'alarms={len(self.arm.alarms)}')
        else:
            print('机械臂: 无数据')
        if not self.hands:
            print('灵巧手: 无数据（话题还没到，或 hand_node 未启动）')
        for side, state in sorted(self.hands.items()):
            if state.online:
                print(f'灵巧手 {side}: online=True pos={list(state.positions)} '
                      f'deg={list(state.joint_angles_deg)} V={state.voltage:.3f} '
                      f'stall={list(state.stall)}')
            else:
                print(f'灵巧手 {side}: online=False last_error={state.last_error}')
        for stream, status in sorted(self.cameras.items()):
            print(f'相机 {stream}: online={status.online} {status.width}x{status.height} '
                  f'seq={status.sequence} age={status.age_ms}ms '
                  f'valid_depth={status.valid_depth_fraction:.3f}')


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=20.0)
    parser.add_argument('--period', type=float, default=2.0)
    args = parser.parse_args()

    rclpy.init()
    node = Watcher()
    try:
        # 三种状态的发布周期不同（机械臂 1s、灵巧手更慢），按固定节拍打印。
        # 不要用"到期秒数取模"那种写法：它会在多数时刻刚好不成立，
        # 结果是灵巧手那几行迟迟不出现，看起来像节点没发布。
        end = time.monotonic() + args.seconds
        next_dump = time.monotonic()  # 立刻先打一次
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() >= next_dump:
                node.dump()
                next_dump = time.monotonic() + max(args.period, 0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
