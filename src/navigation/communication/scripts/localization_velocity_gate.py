#!/usr/bin/env python3
"""Fail-closed velocity gate for the Z-Localization integration."""
import math


def reverse_to_map(speed, yaw):
    """Convert Nav2's body-frame reverse command to the chassis map frame."""
    return speed * math.cos(yaw), speed * math.sin(yaw)


class Gate:
    def __init__(self, state_timeout=2.0, odom_timeout=0.5, command_timeout=0.25,
                 max_speed=3.0, margin=0.3, max_gap=5.0, path_start_tolerance=0.5,
                 max_yaw_rate=3.0, yaw_margin=0.3, stable_time=1.0,
                 stable_distance=0.05, stable_yaw=0.1):
        self.state_timeout, self.odom_timeout = state_timeout, odom_timeout
        self.command_timeout, self.max_speed = command_timeout, max_speed
        self.margin, self.max_gap = margin, max_gap
        self.path_start_tolerance = path_start_tolerance
        self.max_yaw_rate, self.yaw_margin = max_yaw_rate, yaw_margin
        self.stable_time, self.stable_distance, self.stable_yaw = stable_time, stable_distance, stable_yaw
        self.trusted = False
        self.last_state = None
        self.last_odom = None
        self.anchor = None
        self.recovery_anchor = None
        self.trusted_since = None
        self.pose_ready_at = None
        self.pose_ready_stamp = None
        self.path_ready = False
        self.latched = False
        self.latch_reason = None
        self.stable_origin = None
        self.stable_latest = None
        self.last_command = None
        self.recovery_active = False
        self.recovery_valid = False
        self.path_after = None

    def blocked(self):
        if self.trusted and self.anchor is not None:
            self.recovery_anchor = self.anchor
        self.trusted = False
        self.trusted_since = None
        self.pose_ready_at = None
        self.pose_ready_stamp = None
        self.path_ready = False
        self.last_command = None
        if self.recovery_active:
            self.recovery_valid = False
        self.stable_origin = None
        self.stable_latest = None

    def _observe_latched_pose(self, x, y, yaw, stamp, now):
        previous = self.stable_latest
        origin = self.stable_origin
        dyaw = abs(math.atan2(math.sin(yaw - origin[2]), math.cos(yaw - origin[2]))) if origin else 0.0
        if (origin is None or previous is None or stamp <= previous[3] or now < previous[4] or
                now - previous[4] > self.odom_timeout or
                math.hypot(x - origin[0], y - origin[1]) > self.stable_distance or
                dyaw > self.stable_yaw):
            self.stable_origin = (x, y, yaw, stamp, now)
        self.stable_latest = (x, y, yaw, stamp, now)

    def _stable(self, now):
        return (self.trusted and self.last_state is not None and
                0 <= now - self.last_state <= self.state_timeout and
                self.stable_origin is not None and self.stable_latest is not None and
                0 <= now - self.stable_latest[4] <= self.odom_timeout and
                self.stable_latest[3] - self.stable_origin[3] >= self.stable_time)

    def _rearm(self, now):
        x, y, yaw, _, _ = self.stable_latest
        self.latched = False
        self.latch_reason = None
        self.anchor = (x, y, yaw, now)
        self.recovery_anchor = None
        self.trusted_since = now
        self.pose_ready_at = None
        self.pose_ready_stamp = None
        self.last_odom = None
        self.path_ready = False
        self.last_command = None
        self.stable_origin = None
        self.stable_latest = None

    def confirm_recovery(self, now):
        """Operator confirms the robot's actual position after a latched discontinuity."""
        if not self.latched:
            return False, 'gate is not latched'
        if not self._stable(now):
            return False, 'fresh trusted localization must remain stable before confirmation'
        self._rearm(now)
        return True, 'confirmation accepted; waiting for fresh pose, path and command'

    def update_state(self, trusted, now):
        if not trusted:
            self.blocked()
        elif not self.trusted:
            self.trusted = True
            self.trusted_since = now
            self.pose_ready_at = None
            self.pose_ready_stamp = None
            self.path_ready = False
            self.last_command = None
        self.last_state = now

    def update_odom(self, x, y, yaw, stamp, now):
        if not self.trusted or not all(map(math.isfinite, (x, y, yaw, stamp, now))):
            return
        if stamp < self.trusted_since or stamp > now + 0.05 or now - stamp > self.odom_timeout:
            return
        if self.latched:
            self._observe_latched_pose(x, y, yaw, stamp, now)
            if self.latch_reason == 'gap' and self.recovery_anchor and self._stable(now):
                ax, ay, old_yaw, _ = self.recovery_anchor
                dyaw = abs(math.atan2(math.sin(yaw - old_yaw), math.cos(yaw - old_yaw)))
                if math.hypot(x - ax, y - ay) <= self.margin and dyaw <= self.yaw_margin:
                    self._rearm(now)
            return
        if self.pose_ready_at is None and self.recovery_anchor is not None:
            ax, ay, old_yaw, at = self.recovery_anchor
            gap = now - at
            dyaw = abs(math.atan2(math.sin(yaw - old_yaw), math.cos(yaw - old_yaw)))
            if (gap < 0.0 or math.hypot(x - ax, y - ay) > self.margin + self.max_speed * gap or
                    dyaw > self.yaw_margin + self.max_yaw_rate * gap or gap > self.max_gap):
                self.latched = True
                self.latch_reason = 'gap' if gap > self.max_gap else 'discontinuity'
                self._observe_latched_pose(x, y, yaw, stamp, now)
                return
        self.last_odom = (x, y, stamp)
        if self.pose_ready_at is None:
            self.pose_ready_at = now
            self.pose_ready_stamp = stamp
        self.anchor = (x, y, yaw, now)
        self.recovery_anchor = None

    def update_path(self, stamp, x, y, now):
        if self.recovery_active or not self.trusted or self.latched or self.last_odom is None or self.pose_ready_at is None:
            return
        if not all(map(math.isfinite, (stamp, x, y, now))):
            return
        ox, oy, _ = self.last_odom
        if stamp >= self.pose_ready_stamp and stamp >= self.trusted_since and \
           (self.path_after is None or stamp >= self.path_after) and stamp <= now + 0.05 and \
           math.hypot(x - ox, y - oy) <= self.path_start_tolerance:
            self.path_ready = True

    def update_recovery(self, active, now):
        """Switch sources only on a BackUp action transition."""
        if active == self.recovery_active:
            return False
        self.recovery_active = active
        self.recovery_valid = active and self.trusted and not self.latched
        self.path_ready = False
        self.path_after = now
        self.last_command = None
        return True

    def update_command(self, now):
        self.last_command = now

    def allowed(self, now):
        if self.last_state is None or now < self.last_state or now - self.last_state > self.state_timeout:
            self.blocked()
            return False
        if not self.trusted or self.pose_ready_at is None:
            return False
        if self.last_odom is None or now + 0.05 < self.last_odom[2] or now - self.last_odom[2] > self.odom_timeout:
            self.blocked()
            return False
        source_ready = self.recovery_valid if self.recovery_active else self.path_ready
        return (self.trusted and not self.latched and source_ready and self.last_command is not None
                and 0 <= now - self.last_command <= self.command_timeout)


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from geometry_msgs.msg import Twist
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger
    from ros_interfaces.msg import MpcPositionCommand

    class VelocityGate(Node):
        def __init__(self):
            super().__init__('localization_velocity_gate')
            for name, value in [('state_timeout', 2.0), ('odom_timeout', 0.5),
                                ('command_timeout', 0.25), ('max_speed', 3.0),
                                ('margin', 0.3), ('max_gap', 5.0), ('path_start_tolerance', 0.5),
                                ('max_yaw_rate', 3.0), ('yaw_margin', 0.3),
                                ('stable_time', 1.0), ('stable_distance', 0.05), ('stable_yaw', 0.1)]:
                self.declare_parameter(name, value)
            params = {name: float(self.get_parameter(name).value) for name in
                      ('state_timeout', 'odom_timeout', 'command_timeout', 'max_speed',
                       'margin', 'max_gap', 'path_start_tolerance', 'max_yaw_rate', 'yaw_margin',
                       'stable_time', 'stable_distance', 'stable_yaw')}
            if not all(math.isfinite(v) and v > 0 for v in params.values()):
                raise ValueError('all safety gate parameters must be finite and positive')
            self.gate = Gate(**params)
            self.pub = self.create_publisher(Twist, '/cmd_vel_guarded', 10)
            self.status_pub = self.create_publisher(Bool, '/localization_velocity_gate/allowed', 10)
            self.create_subscription(String, '/backend_node/localization_state', self.state,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE))
            self.create_subscription(Odometry, '/aft_mapped_to_init', self.odom,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.create_subscription(MpcPositionCommand, '/opt_path', self.path, 10)
            self.create_subscription(Twist, '/cmd_vel_mpc', self.command, 10)
            self.create_subscription(Twist, '/cmd_vel_recovery', self.recovery_command, 10)
            self.create_subscription(GoalStatusArray, '/backup/_action/status', self.recovery_status,
                QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE))
            self.create_service(Trigger, '~/confirm_recovery', self.confirm_recovery)
            self.create_timer(0.05, self.watchdog)
            self._last_reason = ''

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def state(self, msg):
            fields = dict(part.split('=', 1) for part in msg.data.split(';') if '=' in part)
            previous = self.gate.trusted
            self.gate.update_state(fields.get('pose_trusted') == 'true', self.now())
            if self.gate.trusted != previous:
                self.get_logger().info(f'Localization trusted={self.gate.trusted} sim_time={self.now():.3f}')
            if not self.gate.trusted:
                self.pub.publish(Twist())
                self.status_pub.publish(Bool(data=False))

        def odom(self, msg):
            p, q, stamp = msg.pose.pose.position, msg.pose.pose.orientation, msg.header.stamp
            if msg.header.frame_id != 'map':
                return
            norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
            if not math.isfinite(norm) or norm < 1e-6:
                return
            x, y, z, w = q.x/norm, q.y/norm, q.z/norm, q.w/norm
            yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
            was_latched = self.gate.latched
            self.gate.update_odom(p.x, p.y, yaw, stamp.sec + stamp.nanosec * 1e-9, self.now())
            if was_latched and not self.gate.latched:
                self.get_logger().info('Stable recovery near the previous pose; waiting for a fresh trajectory.')
            if self.gate.latched:
                self.pub.publish(Twist())
                self.status_pub.publish(Bool(data=False))
                self.get_logger().error(f'Recovery gate latched: {self.gate.latch_reason}.', throttle_duration_sec=2.0)

        def confirm_recovery(self, request, response):
            del request
            response.success, response.message = self.gate.confirm_recovery(self.now())
            return response

        def path(self, msg):
            if not msg.cmds or msg.header.frame_id != 'map':
                return
            p, s = msg.cmds[0].position, msg.header.stamp
            previous = self.gate.path_ready
            self.gate.update_path(s.sec + s.nanosec * 1e-9, p.x, p.y, self.now())
            if self.gate.path_ready and not previous:
                self.get_logger().info(f'Fresh trajectory accepted sim_time={self.now():.3f}')

        def command(self, msg):
            if self.gate.recovery_active:
                return
            self.gate.update_command(self.now())
            allowed = self.gate.allowed(self.now())
            self.pub.publish(msg if allowed else Twist())
            self.status_pub.publish(Bool(data=allowed))

        def recovery_status(self, msg):
            active = any(s.status == GoalStatus.STATUS_EXECUTING for s in msg.status_list)
            if self.gate.update_recovery(active, self.now()):
                self.pub.publish(Twist())
                self.status_pub.publish(Bool(data=False))
                self.get_logger().info(f'BackUp action active={active}')

        def recovery_command(self, msg):
            if not self.gate.recovery_active:
                return
            values = (msg.linear.x, msg.linear.y, msg.linear.z,
                      msg.angular.x, msg.angular.y, msg.angular.z)
            if not all(map(math.isfinite, values)) or msg.linear.x > 0 or any(v != 0 for v in values[1:]):
                self.gate.last_command = None
                self.pub.publish(Twist())
                self.status_pub.publish(Bool(data=False))
                return
            self.gate.update_command(self.now())
            allowed = self.gate.allowed(self.now())
            output = Twist()
            if allowed:
                output.linear.x, output.linear.y = reverse_to_map(msg.linear.x, self.gate.anchor[2])
            self.pub.publish(output)
            self.status_pub.publish(Bool(data=allowed))

        def watchdog(self):
            allowed = self.gate.allowed(self.now())
            self.status_pub.publish(Bool(data=allowed))
            if not allowed:
                self.pub.publish(Twist())

    rclpy.init()
    node = VelocityGate()
    try:
        rclpy.spin(node)
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
