"""相机 ROS2 节点：发布链路状态；可选把 bridge 的 JPEG 转成 CompressedImage。

原始图像由既有 Orbbec ROS2 节点发布在 /guohua/camera/color/image_raw 与
/guohua/camera/depth/image_raw（sensor_msgs/Image）。本节点只负责：
  1. /guohua/camera/status —— 两路链路状态（在线、分辨率、帧序号、新鲜度、有效深度占比）
  2. 可选的 /guohua/camera/{rgb,depth}/compressed —— 走 bridge 的 JPEG 通路
"""
from __future__ import annotations

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Header

from guohua_msgs.msg import CameraStatus

from .bridge_client import BridgeClient

STREAMS = ('rgb', 'depth')


class CameraNode(Node):
    def __init__(self) -> None:
        super().__init__('guohua_camera_node')
        self.declare_parameter('bridge_base', 'http://127.0.0.1:8765')
        self.declare_parameter('bridge_key', '~/.config/robot-agent/guohua-bridge.key')
        self.declare_parameter('robot_id', 'guohua_01')
        self.declare_parameter('status_period_sec', 1.0)
        self.declare_parameter('publish_compressed', False)
        self.declare_parameter('compressed_period_sec', 0.2)

        self.bridge = BridgeClient(self.get_parameter('bridge_base').value,
                                   self.get_parameter('bridge_key').value,
                                   self.get_parameter('robot_id').value)
        self.status_pubs = {s: self.create_publisher(CameraStatus, f'/guohua/camera/{s}/status', 10)
                            for s in STREAMS}
        self.compressed_pubs = {}
        if self.get_parameter('publish_compressed').value:
            for stream in STREAMS:
                self.compressed_pubs[stream] = self.create_publisher(
                    CompressedImage, f'/guohua/camera/{stream}/compressed', 10)
            self.create_timer(float(self.get_parameter('compressed_period_sec').value),
                              self._publish_compressed)
        self.create_timer(float(self.get_parameter('status_period_sec').value), self._publish_status)
        self.get_logger().info(
            'guohua camera node ready: /guohua/camera/{rgb,depth}/status'
            + (' + /compressed' if self.compressed_pubs else ''))

    def _publish_status(self) -> None:
        for stream in STREAMS:
            msg = CameraStatus()
            msg.header = Header()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.stream = stream
            try:
                payload = self.bridge.camera_status(stream)
            except Exception as exc:  # noqa: BLE001
                msg.online = False
                msg.last_error = str(exc)
                self.status_pubs[stream].publish(msg)
                continue
            msg.online = bool(payload.get('online'))
            msg.last_error = str(payload.get('error') or '')
            msg.width = int(payload.get('width') or 0)
            msg.height = int(payload.get('height') or 0)
            msg.sequence = int(payload.get('sequence') or 0)
            msg.age_ms = int(payload.get('age_ms') or 0)
            msg.suitable_for_control = bool(payload.get('suitable_for_control'))
            msg.rgb_depth_aligned = bool(payload.get('rgb_depth_aligned'))
            msg.valid_depth_fraction = float(payload.get('valid_depth_fraction') or 0.0)
            self.status_pubs[stream].publish(msg)

    def _publish_compressed(self) -> None:
        for stream in STREAMS:
            try:
                data = self.bridge.camera_jpeg(stream)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f'{stream} JPEG 获取失败：{exc}')
                continue
            if not data or data[:2] != b'\xff\xd8':
                self.get_logger().warn(f'{stream} 返回的不是 JPEG（{len(data)} 字节）')
                continue
            msg = CompressedImage()
            msg.header = Header()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.format = 'jpeg'
            # 直接赋 bytes：rclpy 对 uint8[] 接受 bytes。
            # 原来写的是 list(data)——一张 JPEG 会构造数万个 Python int，
            # 又要在序列化时转回去；5 Hz × 2 路且 spin 是单线程，会拖慢状态发布。
            msg.data = data
            self.compressed_pubs[stream].publish(msg)


def main() -> None:
    rclpy.init()
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
