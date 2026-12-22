"""Read-only ROS2 FK/IK services and per-arm DH TF chains."""
from __future__ import annotations

import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

from guohua_msgs.srv import ComputeArmFK, ComputeArmIK

from .kinematics import fk, frames, ik, quaternion


ARMS = ('left', 'right')


def _fill_pose(pose, transform):
    pose.position.x, pose.position.y, pose.position.z = [transform[i][3] for i in range(3)]
    (pose.orientation.x, pose.orientation.y,
     pose.orientation.z, pose.orientation.w) = quaternion(transform)


def _target_matrix(pose):
    x, y, z, w = (pose.orientation.x, pose.orientation.y,
                   pose.orientation.z, pose.orientation.w)
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(norm) or abs(norm - 1.) > 0.01:
        raise ValueError('target quaternion must be normalized')
    x, y, z, w = (v / norm for v in (x, y, z, w))
    return [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w), pose.position.x],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w), pose.position.y],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y), pose.position.z],
            [0., 0., 0., 1.]]


class KinematicsNode(Node):
    def __init__(self):
        super().__init__('guohua_kinematics_node')
        self.tf = TransformBroadcaster(self)
        self.current_joints = {}
        self.pose_pubs = {arm: self.create_publisher(
            PoseStamped, f'/guohua/arm/{arm}/flange_pose', 10) for arm in ARMS}
        self.create_subscription(JointState, '/guohua/arm/joint_states', self._on_joints, 10)
        self.create_service(ComputeArmFK, '/guohua/arm/compute_fk', self._fk)
        self.create_service(ComputeArmIK, '/guohua/arm/compute_ik', self._ik)
        self.get_logger().info('arm-local FK/IK and TF ready; no body mounting or motion output')

    def _on_joints(self, message):
        sample = dict(zip(message.name, message.position))
        for arm in ARMS:
            names = [f'{arm}_joint_{i}' for i in range(1, 8)]
            if not all(name in sample for name in names):
                continue
            values = [sample[name] for name in names]
            try:
                transforms = list(frames(arm, values))
                flange = fk(arm, values)
            except ValueError as exc:
                self.get_logger().warn(f'{arm} joint state rejected: {exc}')
                continue
            self.current_joints[arm] = (tuple(values), time.monotonic())
            parent = f'{arm}_arm_base'
            for i, transform in enumerate(transforms, 1):
                child = f'{arm}_link_{i}' if i < 7 else f'{arm}_flange'
                msg = TransformStamped()
                msg.header.stamp = message.header.stamp
                msg.header.frame_id, msg.child_frame_id = parent, child
                msg.transform.translation.x = transform[0][3]
                msg.transform.translation.y = transform[1][3]
                msg.transform.translation.z = transform[2][3]
                (msg.transform.rotation.x, msg.transform.rotation.y,
                 msg.transform.rotation.z, msg.transform.rotation.w) = quaternion(transform)
                self.tf.sendTransform(msg)
                parent = child
            pose = PoseStamped()
            pose.header.stamp = message.header.stamp
            pose.header.frame_id = f'{arm}_arm_base'
            _fill_pose(pose.pose, flange)
            self.pose_pubs[arm].publish(pose)

    def _fresh_joints(self, arm):
        current = self.current_joints.get(arm)
        if current is None or time.monotonic() - current[1] > 2.5:
            raise ValueError(f'no fresh {arm} joint feedback')
        return current[0]

    def _fk(self, request, response):
        try:
            mode = request.joint_source or (
                'desired' if request.joint_positions_rad else 'actual')
            if mode == 'actual':
                if request.joint_positions_rad:
                    raise ValueError('actual FK must not include desired joint angles')
                joints = self._fresh_joints(request.arm)
                source = 'actual joint feedback'
            elif mode == 'desired':
                if not request.joint_positions_rad:
                    raise ValueError('desired FK requires seven joint_positions_rad')
                joints = request.joint_positions_rad
                source = 'desired joint input'
            else:
                raise ValueError("joint_source must be 'actual' or 'desired'")
            transform = fk(request.arm, joints)
            response.pose.header.stamp = self.get_clock().now().to_msg()
            response.pose.header.frame_id = f'{request.arm}_arm_base'
            _fill_pose(response.pose.pose, transform)
            response.success = True
            response.message = (f'arm base to flange using {source}; '
                                'joint input radians, position output meters')
        except ValueError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _ik(self, request, response):
        try:
            frame = request.target.header.frame_id
            arm = request.arm or next(
                (side for side in ARMS if frame == f'{side}_arm_base'), None)
            if arm not in ARMS:
                raise ValueError('arm must be left/right or inferable from target frame')
            expected = f'{arm}_arm_base'
            if request.target.header.frame_id != expected:
                raise ValueError(f'target frame must be {expected}; transform it with TF first')
            seed = request.seed_positions_rad
            seed_source = 'request'
            if not seed:
                seed = self._fresh_joints(arm)
                seed_source = 'current joint feedback'
            target = _target_matrix(request.target.pose)
            solution, pos_error, rot_error, ok = ik(
                arm, target, seed)
            response.joint_names = [f'{arm}_joint_{i}' for i in range(1, 8)]
            response.joint_positions_rad = solution
            response.position_error_m = pos_error
            response.orientation_error_rad = rot_error
            response.success = ok
            response.message = (f'converged using {seed_source}; computational solution only, '
                                'hardware limits unverified' if ok else
                                f'no convergence using {seed_source}')
        except ValueError as exc:
            response.success = False
            response.message = str(exc)
        return response


def main():
    rclpy.init()
    node = KinematicsNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
