#!/usr/bin/env python3
"""Capture bounded ROG voxel and projection evidence with recorded time skew.

Run only in an isolated simulation. Coordinates and bounds are in camera_init.
The collector never publishes data to the navigation stack.
"""
import argparse
import json
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2


def timestamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def array(msg):
    fields = [f for f in msg.fields if f.datatype == 7 and f.count == 1]
    dtype = np.dtype({'names': [f.name for f in fields],
                      'formats': ['<f4'] * len(fields),
                      'offsets': [f.offset for f in fields], 'itemsize': msg.point_step})
    return np.frombuffer(msg.data, dtype=dtype)


class Capture(Node):
    def __init__(self, output, bounds):
        super().__init__('ground_memory_capture')
        self.output = output
        self.bounds = bounds
        self.pending = {}
        self.used = set()
        self.frames = 0
        self.truth = []
        self.odom = []
        topics = [('occupied', '/rog_map/raw_occupied', PointCloud2),
                  ('unknown', '/rog_map/unknown', PointCloud2),
                  ('height', '/rog_map/layer_height_delta', PointCloud2),
                  ('type', '/rog_map/layer_type', OccupancyGrid),
                  ('reason', '/rog_map/layer_reason', OccupancyGrid)]
        self.subscriptions_kept = [self.create_subscription(
            typ, topic, lambda msg, n=name: self.receive(n, msg), qos_profile_sensor_data)
            for name, topic, typ in topics]
        for name, topic in [('truth', '/sim/ground_truth/odom'),
                            ('odom', '/aft_mapped_to_init')]:
            self.subscriptions_kept.append(self.create_subscription(
                Odometry, topic, lambda msg, n=name: self.pose(n, msg), qos_profile_sensor_data))

    def pose(self, name, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        getattr(self, name).append([timestamp(msg), p.x, p.y, p.z, q.x, q.y, q.z, q.w])

    def receive(self, name, msg):
        key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        frame = self.pending.setdefault(key, {})
        frame[name] = msg
        for old in sorted(self.pending)[:-8]:
            del self.pending[old]
        if key in self.used or not all(k in frame for k in ('type', 'reason', 'height')):
            if name in ('occupied', 'unknown'):
                for candidate in sorted(self.pending):
                    if candidate not in self.used and all(k in self.pending[candidate] for k in ('type', 'reason', 'height')):
                        self.try_save(candidate)
            return
        self.try_save(key)

    def try_save(self, key):
        frame = self.pending[key]
        candidates = [k for k, v in self.pending.items() if 'occupied' in v and 'unknown' in v]
        if not candidates:
            return
        stamp = key[0] + key[1] * 1e-9
        nearest = min(candidates, key=lambda k: abs(k[0] + k[1] * 1e-9 - stamp))
        skew = nearest[0] + nearest[1] * 1e-9 - stamp
        if abs(skew) > 0.05:
            return
        voxel_frame = self.pending[nearest]
        grid, reason = frame['type'], frame['reason']
        if (grid.info.width, grid.info.height) != (reason.info.width, reason.info.height):
            raise ValueError('projection dimensions differ')
        xmin, xmax, ymin, ymax, zmin, zmax = self.bounds
        clouds = {}
        for field in ('occupied', 'unknown', 'height'):
            points = array((frame if field == 'height' else voxel_frame)[field])
            keep = ((points['x'] >= xmin) & (points['x'] < xmax) &
                    (points['y'] >= ymin) & (points['y'] < ymax))
            if field != 'height':
                keep &= (points['z'] >= zmin) & (points['z'] < zmax)
            clouds[field] = points[keep].copy()
        np.savez_compressed(self.output / f'frame_{self.frames:05d}.npz', **clouds,
                            grid=np.asarray(grid.data, dtype=np.int8),
                            reason=np.asarray(reason.data, dtype=np.int8),
                            stamp=timestamp(grid), resolution=grid.info.resolution,
                            voxel_stamp=nearest[0] + nearest[1] * 1e-9, skew_s=skew,
                            origin=np.array([grid.info.origin.position.x, grid.info.origin.position.y]),
                            shape=np.array([grid.info.height, grid.info.width]))
        self.frames += 1
        self.used.add(key)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--bounds', nargs=6, required=True, type=float)
    parser.add_argument('--duration', type=float, default=30.0, help='wall-clock seconds')
    args = parser.parse_args()
    if args.duration <= 0 or any(args.bounds[i] >= args.bounds[i + 1] for i in (0, 2, 4)):
        parser.error('invalid duration or bounds')
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = Capture(args.output, args.bounds)
    start = time.monotonic()
    try:
        while time.monotonic() - start < args.duration:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        np.savez_compressed(args.output / 'poses.npz', truth=np.asarray(node.truth),
                            odom=np.asarray(node.odom))
        (args.output / 'metadata.json').write_text(json.dumps(
            {'frames': node.frames, 'bounds': args.bounds, 'duration_wall_s': time.monotonic() - start,
             'truth_poses': len(node.truth), 'odom_poses': len(node.odom),
             'sync': 'projection messages exact; voxel messages exact; nearest bundles within 0.05 s (not atomic)',
             'frame': 'camera_init'}, indent=2) + '\n')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if node.frames == 0 or not node.truth:
        raise RuntimeError('capture has no synchronized frames or truth odometry')


if __name__ == '__main__':
    main()
