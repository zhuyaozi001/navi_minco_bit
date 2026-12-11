#!/usr/bin/env python3
"""Apply a straight constant-speed pose reference in an isolated Gazebo world.

This bypasses chassis dynamics and collisions. It is not a navigation input;
the truth odometry is retained solely to check actual motion against the reference.
"""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import Imu
from nav_msgs.msg import OccupancyGrid


class Driver(Node):
    def __init__(self, args):
        super().__init__('ground_benchmark_driver', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.args = args
        self.client = self.create_client(SetEntityPose, args.service)
        self.start = None
        self.pending = None
        self.sent = 0
        self.completed = 0
        self.failed = 0
        self.done = False
        self.map_ready = False
        self.create_subscription(OccupancyGrid, '/rog_map/layer_type', self.on_map, qos_profile_sensor_data)
        self.imu_pub = self.create_publisher(Imu, '/sim/imu', qos_profile_sensor_data)
        self.timer = self.create_timer(0.05, self.tick)
        self.imu_timer = self.create_timer(0.005, self.imu_tick)

    def reference(self, elapsed):
        ramp = self.args.ramp
        speed = self.args.speed
        distance = self.args.distance
        if elapsed <= 0:
            return 0.0, 0.0
        if elapsed < ramp:
            return 0.5 * speed / ramp * elapsed**2, -speed / ramp
        cruise_end = distance / speed
        if elapsed < cruise_end:
            return speed * (elapsed - ramp / 2), 0.0
        if elapsed < cruise_end + ramp:
            dt = elapsed - cruise_end
            return distance - speed * ramp / 2 + speed * dt - 0.5 * speed / ramp * dt**2, speed / ramp
        return distance, 0.0

    def imu_tick(self):
        now = self.get_clock().now()
        if now.nanoseconds <= 0:
            return
        elapsed = now.nanoseconds * 1e-9 - self.start if self.start is not None else -1
        _, acceleration_x = self.reference(elapsed)
        msg = Imu()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'sim_lidar'
        msg.orientation.z = math.sin(self.args.yaw / 2)
        msg.orientation.w = math.cos(self.args.yaw / 2)
        msg.linear_acceleration.x = acceleration_x * math.cos(self.args.yaw)
        msg.linear_acceleration.y = -acceleration_x * math.sin(self.args.yaw)
        msg.linear_acceleration.z = 9.81
        self.imu_pub.publish(msg)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0 or not self.client.service_is_ready() or not self.map_ready:
            return
        if self.start is None:
            self.start = now + self.args.delay
        elapsed = now - self.start
        if elapsed < 0 or self.pending is not None:
            return
        if elapsed > self.args.distance / self.args.speed + self.args.ramp:
            self.done = True
            return
        pose = SetEntityPose.Request()
        pose.entity.name = self.args.model
        pose.entity.type = Entity.MODEL
        pose.pose.position.x = self.args.x - self.reference(elapsed)[0]
        pose.pose.position.y = self.args.y
        pose.pose.position.z = self.args.z
        pose.pose.orientation.z = math.sin(self.args.yaw / 2.0)
        pose.pose.orientation.w = math.cos(self.args.yaw / 2.0)
        self.sent += 1
        self.pending = self.client.call_async(pose)
        self.pending.add_done_callback(self.on_response)

    def on_map(self, msg):
        self.map_ready = bool(msg.data)

    def on_response(self, future):
        try:
            if future.result().success:
                self.completed += 1
            else:
                self.failed += 1
        except Exception:
            self.failed += 1
        self.pending = None


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--service', default='/world/default/set_pose')
    p.add_argument('--model', default='sentry')
    p.add_argument('--x', type=float, required=True)
    p.add_argument('--y', type=float, required=True)
    p.add_argument('--z', type=float, default=0.15)
    p.add_argument('--yaw', type=float, default=0.0)
    p.add_argument('--speed', type=float, required=True)
    p.add_argument('--distance', type=float, required=True)
    p.add_argument('--delay', type=float, default=3.0)
    p.add_argument('--ramp', type=float, default=0.5)
    p.add_argument('--timeout', type=float, default=100.0)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    if a.speed <= 0 or a.distance <= 0 or a.delay < 0 or a.ramp <= 0 or a.distance < a.speed * a.ramp:
        p.error('speed and distance must be positive and delay nonnegative')
    rclpy.init()
    node = Driver(a)
    start = time.monotonic()
    try:
        while not node.done and time.monotonic() - start < a.timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
        result = {'completed_reference': node.done, 'start_sim': node.start,
                  'end_sim': node.start + a.distance / a.speed + a.ramp if node.start else None,
                  'speed_mps': a.speed, 'distance_m': a.distance, 'sent': node.sent,
                  'completed_requests': node.completed, 'failed_requests': node.failed,
                  'note': 'pose override; physical collision and velocity require independent validation'}
        a.output.write_text(json.dumps(result, indent=2) + '\n')
        if not node.done or node.failed:
            raise RuntimeError('motion reference did not finish successfully')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
