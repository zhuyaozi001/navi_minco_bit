#!/usr/bin/env python3
"""Integrate a high-rate simulated IMU before publishing its 200 Hz measurements."""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu

from sentry_simulation.imu_filter import condition_acceleration, filter_vector


def _rotate(q, v):
    """Rotate a vector with a unit quaternion in x, y, z, w order."""
    x, y, z, w = q
    tx = 2.0 * (y * v[2] - z * v[1])
    ty = 2.0 * (z * v[0] - x * v[2])
    tz = 2.0 * (x * v[1] - y * v[0])
    return (
        v[0] + w * tx + y * tz - z * ty,
        v[1] + w * ty + z * tx - x * tz,
        v[2] + w * tz + x * ty - y * tx,
    )


class ImuIntegrator:
    """Trapezoidal world-frame integration of complete 5 ms intervals."""

    def __init__(self):
        self.last = None
        self.start = None
        self.acceleration = [0.0, 0.0, 0.0]
        self.angular_velocity = [0.0, 0.0, 0.0]
        self.gaps = 0

    def _reset(self):
        self.last = None
        self.start = None
        self.acceleration = [0.0, 0.0, 0.0]
        self.angular_velocity = [0.0, 0.0, 0.0]

    def add(self, stamp_ns, orientation, acceleration, angular_velocity):
        values = tuple(orientation) + tuple(acceleration) + tuple(angular_velocity)
        norm = math.sqrt(sum(x * x for x in orientation))
        if not all(math.isfinite(x) for x in values) or not math.isfinite(norm) or norm < 1e-9:
            self.gaps += 1
            self._reset()
            return None
        q = tuple(x / norm for x in orientation)
        world_a = _rotate(q, acceleration)
        world_w = _rotate(q, angular_velocity)
        previous = self.last
        self.last = (stamp_ns, world_a, world_w)
        if previous is None or stamp_ns - previous[0] != 1_000_000:
            if previous is not None:
                self.gaps += 1
            self.start = stamp_ns
            self.acceleration = [0.0, 0.0, 0.0]
            self.angular_velocity = [0.0, 0.0, 0.0]
            return None
        for axis in range(3):
            self.acceleration[axis] += (previous[1][axis] + world_a[axis]) * 0.0005
            self.angular_velocity[axis] += (previous[2][axis] + world_w[axis]) * 0.0005
        if stamp_ns - self.start < 5_000_000:
            return None
        inverse = (-q[0], -q[1], -q[2], q[3])
        mean_a = _rotate(inverse, tuple(x / 0.005 for x in self.acceleration))
        mean_w = _rotate(inverse, tuple(x / 0.005 for x in self.angular_velocity))
        self.start = stamp_ns
        self.acceleration = [0.0, 0.0, 0.0]
        self.angular_velocity = [0.0, 0.0, 0.0]
        return mean_a, mean_w


class IntegratedImuFilter(Node):
    def __init__(self):
        super().__init__('sentry_sim_imu_integrated_filter')
        self.declare_parameter('input_topic', '/sim/imu_raw')
        self.declare_parameter('output_topic', '/sim/imu')
        self.declare_parameter('acceleration_limit', 29.43)
        self.declare_parameter('angular_velocity_limit', 35.0)
        self.declare_parameter('dynamic_acceleration_limit', 4.0)
        self.declare_parameter('vertical_dynamic_acceleration_limit', 0.0)
        self.integrator = ImuIntegrator()
        self.publisher = self.create_publisher(
            Imu, str(self.get_parameter('output_topic').value), qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            Imu, str(self.get_parameter('input_topic').value), self.callback,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))

    def callback(self, message):
        q = message.orientation
        a = message.linear_acceleration
        w = message.angular_velocity
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        sample = self.integrator.add(stamp, (q.x, q.y, q.z, q.w),
                                     (a.x, a.y, a.z), (w.x, w.y, w.z))
        if sample is None:
            return
        acceleration = condition_acceleration(
            sample[0], (q.x, q.y, q.z, q.w),
            self.get_parameter('acceleration_limit').value,
            self.get_parameter('dynamic_acceleration_limit').value,
            self.get_parameter('vertical_dynamic_acceleration_limit').value)
        angular_velocity = filter_vector(
            sample[1], self.get_parameter('angular_velocity_limit').value)
        if acceleration is None or angular_velocity is None:
            return
        output = Imu()
        output.header = message.header
        output.orientation = message.orientation
        output.orientation_covariance = message.orientation_covariance
        output.angular_velocity_covariance = message.angular_velocity_covariance
        output.linear_acceleration_covariance = message.linear_acceleration_covariance
        output.linear_acceleration.x, output.linear_acceleration.y, output.linear_acceleration.z = acceleration
        output.angular_velocity.x, output.angular_velocity.y, output.angular_velocity.z = angular_velocity
        self.publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = IntegratedImuFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError as exc:
        # Humble can interrupt take_message while its context is shutting down.
        if rclpy.ok() or str(exc) != 'Unable to convert call argument to Python object (compile in debug mode for details)':
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
