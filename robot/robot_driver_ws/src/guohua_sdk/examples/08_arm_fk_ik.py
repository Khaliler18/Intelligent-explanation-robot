#!/usr/bin/env python3
"""Read-only ROS2 FK -> IK demo for one Guohua arm. Sends no motion target."""
import argparse
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from guohua_msgs.srv import ComputeArmFK, ComputeArmIK


def call(node, client, request, timeout=8.0):
    if not client.wait_for_service(timeout_sec=timeout):
        raise RuntimeError('FK/IK service unavailable; start guohua_sdk.launch.py')
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done() or future.result() is None:
        raise RuntimeError('FK/IK service timed out')
    return future.result()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arm', choices=('left', 'right'), required=True)
    parser.add_argument('--seed-offset-deg', type=float, default=4.0,
                        help='IK initial guess offset for each joint; no robot motion')
    args = parser.parse_args()
    rclpy.init()
    node = Node('guohua_fk_ik_demo')
    state = {'joints': None}

    def on_joint_state(message):
        names = [f'{args.arm}_joint_{i}' for i in range(1, 8)]
        samples = dict(zip(message.name, message.position))
        if all(name in samples for name in names):
            state['joints'] = [samples[name] for name in names]

    subscription = node.create_subscription(
        JointState, '/guohua/arm/joint_states', on_joint_state, 10)
    try:
        deadline = node.get_clock().now().nanoseconds + 10_000_000_000
        while state['joints'] is None and node.get_clock().now().nanoseconds < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if state['joints'] is None:
            raise RuntimeError('no arm JointState received in 10 seconds')
        fk_client = node.create_client(ComputeArmFK, '/guohua/arm/compute_fk')
        ik_client = node.create_client(ComputeArmIK, '/guohua/arm/compute_ik')
        fk_request = ComputeArmFK.Request()
        fk_request.arm = args.arm
        fk_request.joint_source = 'actual'
        fk_response = call(node, fk_client, fk_request)
        if not fk_response.success:
            raise RuntimeError(f'FK failed: {fk_response.message}')
        pose = fk_response.pose
        p, q = pose.pose.position, pose.pose.orientation
        print(f'FK {args.arm}: frame={pose.header.frame_id} '
              f'xyz_m=({p.x:.6f}, {p.y:.6f}, {p.z:.6f}) '
              f'xyzw=({q.x:.6f}, {q.y:.6f}, {q.z:.6f}, {q.w:.6f})')
        ik_request = ComputeArmIK.Request()
        ik_request.arm = args.arm
        ik_request.target = pose
        ik_request.seed_positions_rad = [
            angle + math.radians(args.seed_offset_deg) for angle in state['joints']]
        ik_response = call(node, ik_client, ik_request)
        if not ik_response.success:
            raise RuntimeError(f'IK failed: {ik_response.message}')
        print(f'IK {args.arm}: joints_rad={[round(v, 6) for v in ik_response.joint_positions_rad]}')
        print(f'IK residual: {ik_response.position_error_m * 1000:.4f} mm, '
              f'{math.degrees(ik_response.orientation_error_rad):.6f} deg')
        print('Computed only; no motion command was sent.')
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
