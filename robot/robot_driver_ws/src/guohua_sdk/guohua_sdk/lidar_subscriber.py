#!/usr/bin/env python3
"""Read M10P LaserScan and PointCloud2 topics; never send device commands."""
import argparse
import json
import logging
from logging.handlers import RotatingFileHandler
import math
import signal
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2


class LidarSubscriber(Node):
    def __init__(self, namespace, log_file=None):
        super().__init__('m10p_lidar_subscriber')
        prefix = '/' + namespace.strip('/')
        self.started = time.monotonic()
        self.counts = {'scan': 0, 'cloud': 0}
        self.last_received = {}
        self.samples = {}
        self.file_logger = None
        if log_file:
            log_file.parent.mkdir(parents=True, exist_ok=True)
            self.file_logger = logging.getLogger('lidar_status')
            self.file_logger.setLevel(logging.INFO)
            self.file_logger.addHandler(RotatingFileHandler(
                log_file, maxBytes=1024 * 1024, backupCount=2, encoding='utf-8'))
        self.create_subscription(LaserScan, prefix + '/scan', self.on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(PointCloud2, prefix + '/lslidar_point_cloud',
                                 self.on_cloud, qos_profile_sensor_data)
        self.create_timer(5.0, self.report)

    def record(self, kind, msg, sample):
        self.counts[kind] += 1
        self.last_received[kind] = time.monotonic()
        sample.update(frame_id=msg.header.frame_id,
                      stamp_sec=msg.header.stamp.sec,
                      stamp_nanosec=msg.header.stamp.nanosec)
        self.samples[kind] = sample

    def on_scan(self, msg):
        valid = [float(x) for x in msg.ranges
                 if math.isfinite(x) and msg.range_min <= x <= msg.range_max]
        self.record('scan', msg, {
            'bins': len(msg.ranges), 'valid_ranges': len(valid),
            'nearest_m': min(valid) if valid else None,
            'farthest_m': max(valid) if valid else None,
            'angle_min': msg.angle_min, 'angle_max': msg.angle_max,
            'angle_increment': msg.angle_increment,
            'range_min': msg.range_min, 'range_max': msg.range_max,
        })

    def on_cloud(self, msg):
        self.record('cloud', msg, {
            'points': msg.width * msg.height, 'bytes': len(msg.data),
            'point_step': msg.point_step, 'row_step': msg.row_step,
            'height': msg.height, 'width': msg.width,
            'fields': [f.name for f in msg.fields],
            'layout_valid': len(msg.data) == msg.row_step * msg.height,
        })

    def snapshot(self):
        now = time.monotonic()
        duration = now - self.started
        return {
            'duration_s': round(duration, 3), 'counts': dict(self.counts),
            'average_hz': {k: round(v / max(duration, 0.001), 2)
                           for k, v in self.counts.items()},
            'age_s': {k: round(now - v, 3)
                      for k, v in self.last_received.items()},
            'samples': self.samples,
        }

    def report(self):
        snap = self.snapshot()
        scan = snap['samples'].get('scan', {})
        status = json.dumps({
            'counts': snap['counts'], 'average_hz': snap['average_hz'],
            'age_s': snap['age_s'], 'valid_ranges': scan.get('valid_ranges'),
            'nearest_m': scan.get('nearest_m'),
        }, ensure_ascii=False)
        self.get_logger().info(status)
        if self.file_logger:
            self.file_logger.info(status)
        for kind in self.counts:
            if kind not in self.last_received or snap['age_s'][kind] > 2:
                self.get_logger().warning(f'No fresh {kind} data within 2 seconds')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--namespace', default='x10')
    parser.add_argument('--duration', type=float, default=0,
                        help='Seconds to run; 0 runs until Ctrl+C')
    parser.add_argument('--json-output', type=Path)
    parser.add_argument('--log-file', type=Path,
                        help='Optional status log, rotated at 1 MiB with 2 backups')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = LidarSubscriber(args.namespace, args.log_file)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if args.duration > 0 and time.monotonic() - node.started >= args.duration:
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        result = node.snapshot()
        scan = result['samples'].get('scan', {})
        cloud = result['samples'].get('cloud', {})
        result['ok'] = (
            all(n > 0 for n in result['counts'].values())
            and all(result['age_s'].get(k, 999) < 2 for k in node.counts)
            and scan.get('valid_ranges', 0) > 0
            and cloud.get('points', 0) > 0
            and cloud.get('layout_valid', False)
            and {'x', 'y', 'z'}.issubset(cloud.get('fields', []))
            and scan.get('frame_id') == cloud.get('frame_id')
        )
        if args.json_output:
            args.json_output.parent.mkdir(parents=True, exist_ok=True)
            args.json_output.write_text(json.dumps(result, indent=2), encoding='utf-8')
        print(json.dumps(result, indent=2))
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if result['ok'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
