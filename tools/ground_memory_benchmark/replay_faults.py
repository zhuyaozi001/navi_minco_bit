#!/usr/bin/env python3
"""Replay recorded ROG input with one controlled perturbation per run."""
import argparse
import json
import sqlite3
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2


def point_view(msg):
    fields = [f for f in msg.fields if f.datatype == 7 and f.count == 1]
    dtype = np.dtype({'names': [f.name for f in fields], 'formats': ['<f4'] * len(fields),
                      'offsets': [f.offset for f in fields], 'itemsize': msg.point_step})
    return np.frombuffer(msg.data, dtype=dtype)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--input', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--fault', choices=['none', 'ground_point', 'pose_shift'], required=True)
    p.add_argument('--timeout', type=float, default=90.)
    args = p.parse_args()
    db = sqlite3.connect(f'file:{args.input}?mode=ro', uri=True)
    first = db.execute('select min(stamp) from messages').fetchone()[0]
    if first is None:
        raise ValueError('empty input')
    rclpy.init()
    node = Node('ground_benchmark_replay', parameter_overrides=[Parameter('use_sim_time', value=True)])
    cloud = node.create_publisher(PointCloud2, '/fireline/replay_cloud', qos_profile_sensor_data)
    odom = node.create_publisher(Odometry, '/fireline/replay_odom', qos_profile_sensor_data)
    start_wall = time.monotonic()
    injected = []
    counts = {'cloud': 0, 'odom': 0}
    try:
        while ((cloud.get_subscription_count() == 0 or odom.get_subscription_count() == 0 or
                node.get_clock().now().nanoseconds == 0) and time.monotonic() - start_wall < args.timeout):
            rclpy.spin_once(node, timeout_sec=.05)
        if cloud.get_subscription_count() == 0 or odom.get_subscription_count() == 0:
            raise RuntimeError('ROG replay subscribers not ready')
        start_sim = node.get_clock().now().nanoseconds * 1e-9 + 1.0
        for name, original_stamp, raw in db.execute('select topic,stamp,data from messages order by stamp,rowid'):
            target = start_sim + original_stamp - first
            while node.get_clock().now().nanoseconds * 1e-9 < target:
                if time.monotonic() - start_wall > args.timeout:
                    raise TimeoutError('replay timed out')
                rclpy.spin_once(node, timeout_sec=.01)
            msg = deserialize_message(raw, PointCloud2 if name == 'cloud' else Odometry)
            msg.header.stamp = node.get_clock().now().to_msg()
            if args.fault == 'pose_shift' and 11.0 <= original_stamp < 12.0:
                if name == 'cloud':
                    points = point_view(msg)
                    points['x'] += .10
                else:
                    msg.pose.pose.position.x += .10
                injected.append({'topic': name, 'source_stamp': original_stamp, 'shift_x_m': .10})
            if args.fault == 'ground_point' and name == 'cloud' and 10.2 <= original_stamp < 11.0 and not injected:
                points = point_view(msg)
                ids = np.flatnonzero((points['x'] > -2.05) & (points['x'] < -2.0) &
                                     (points['y'] > .05) & (points['y'] < .10) & (points['z'] < -.10))
                if len(ids):
                    i = int(ids[0])
                    before = float(points['z'][i])
                    points['z'][i] += .10
                    injected.append({'topic': name, 'source_stamp': original_stamp,
                                     'index': i, 'z_before': before, 'z_after': float(points['z'][i])})
            (cloud if name == 'cloud' else odom).publish(msg)
            counts[name] += 1
            rclpy.spin_once(node, timeout_sec=0)
        if args.fault != 'none' and not injected:
            raise RuntimeError('requested fault did not trigger')
        args.output.write_text(json.dumps({'fault': args.fault, 'input_first_stamp': first,
                                          'replay_start_sim': start_sim, 'published': counts,
                                          'injections': injected}, indent=2) + '\n')
    finally:
        db.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
