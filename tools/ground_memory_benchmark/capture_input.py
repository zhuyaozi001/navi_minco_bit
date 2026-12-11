#!/usr/bin/env python3
"""Stream the moving ROG input to a bounded on-disk SQLite recording."""
import argparse
import json
import sqlite3
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2


class InputCapture(Node):
    def __init__(self, path, limit):
        super().__init__('ground_benchmark_input_capture')
        self.db = sqlite3.connect(path)
        self.db.execute('CREATE TABLE messages(topic TEXT, stamp REAL, frame TEXT, data BLOB)')
        self.count = {'cloud': 0, 'odom': 0}
        self.total = 0
        self.limit = limit
        self.create_subscription(PointCloud2, '/cloud_registered_full',
                                 lambda msg: self.record('cloud', msg), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/aft_mapped_to_init',
                                 lambda msg: self.record('odom', msg), qos_profile_sensor_data)

    def record(self, name, msg):
        if self.total >= self.limit:
            return
        data = serialize_message(msg)
        if self.total + len(data) > self.limit:
            self.total = self.limit
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.db.execute('INSERT INTO messages VALUES (?, ?, ?, ?)',
                        (name, stamp, msg.header.frame_id, data))
        self.total += len(data)
        self.count[name] += 1
        if sum(self.count.values()) % 20 == 0:
            self.db.commit()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=55.)
    parser.add_argument('--limit-mb', type=int, default=180)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = InputCapture(args.output / 'input.sqlite', args.limit_mb * 1_000_000)
    start = time.monotonic()
    try:
        while time.monotonic() - start < args.duration and node.total < node.limit:
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.db.commit()
        meta = {'count': node.count, 'serialized_bytes': node.total,
                'limit_bytes': node.limit, 'duration_wall_s': time.monotonic()-start,
                'recording_complete': node.total < node.limit}
        (args.output / 'metadata.json').write_text(json.dumps(meta, indent=2) + '\n')
        node.db.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if not all(node.count.values()):
        raise RuntimeError('missing cloud or odometry input')


if __name__ == '__main__':
    main()
