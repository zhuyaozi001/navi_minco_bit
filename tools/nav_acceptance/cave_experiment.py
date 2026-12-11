#!/usr/bin/env python3
"""Parameterized, eval-only ROG cave diagnostics using existing ROS topics."""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import subprocess
import threading
import time
from collections import Counter, defaultdict, deque
from pathlib import Path

import rclpy
import yaml
from hole_crossing import evaluate_hole_crossings, write_hole_crossing_outputs
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from tf2_ros import Buffer, TransformListener

TYPE_NAMES = {0: "UNKNOWN", 33: "FREE", 66: "PASSABLE", 100: "OCCUPIED"}
REASON_NAMES = {
    0: "INSUFFICIENT_OBSERVATION",
    1: "EMPTY_COLUMN",
    2: "THIN_SURFACE",
    3: "SOLID_VERTICAL_WALL",
    4: "HOLLOW_TUNNEL",
    5: "AMBIGUOUS_OCCUPIED",
    6: "NEIGHBORHOOD_HOLE_FILL",
}
FIELDS = [
    "stamp", "phase", "probe", "map_x", "map_y", "rog_x", "rog_y",
    "rog_type", "rog_reason", "rog_confidence", "rog_occupancy_ratio",
    "rog_mask_occupied", "height_delta", "occupied_z_max",
    "ground_z", "ceiling_z", "vertical_clearance",
    "body_occupied", "body_free", "body_unknown", "esdf", "field_age_ms",
    "rog_stamp", "rog_synchronized", "obstacle_x", "obstacle_y", "obstacle_distance",
    "obstacle_type", "obstacle_reason", "obstacle_height_delta", "obstacle_z_min",
    "obstacle_z_max", "obstacle_occupancy_ratio", "obstacle_ground_z",
    "obstacle_ceiling_z", "obstacle_clearance",
    "obstacle_body_occupied", "obstacle_body_free", "obstacle_body_unknown",
    "obstacle_ground_support", "obstacle_ground_median", "obstacle_ground_deviation",
    "global_cost", "gt_x", "gt_y", "gt_z", "gt_yaw", "gt_speed",
    "est_x", "est_y", "est_z", "est_yaw", "est_stamp", "lio_yaw", "lio_stamp",
    "tf_lio_skew_ms", "localization_valid", "localization_invalid_reason",
    "lio_yaw_error", "lio_speed", "anchor_error", "yaw_error",
    "lidar_points", "lidar_offset_max", "lidar_age_ms",
    "imu_raw_dyn_x", "imu_raw_dyn_y", "imu_raw_dyn_z",
    "imu_filtered_dyn_x", "imu_filtered_dyn_y", "imu_filtered_dyn_z",
    "imu_raw_gyro_norm", "imu_filtered_gyro_norm", "imu_age_ms",
    "opt_path_age", "cmd_speed",
]
PATH_FIELDS = ["stamp", "phase", "source", "attempt", "point_index", "x", "y"]
ROUTE_FIELDS = [
    "stamp", "rog_stamp", "phase", "source", "attempt", "point_index", "map_x", "map_y",
    "rog_x", "rog_y", "esdf", "global_cost", "rog_type", "rog_reason",
    "rog_occupancy_ratio", "height_delta", "occupied_z_max", "ground_z",
    "ceiling_z", "vertical_clearance", "body_occupied", "body_free", "body_unknown",
    "obstacle_x", "obstacle_y", "obstacle_distance", "obstacle_type",
    "obstacle_reason", "obstacle_height_delta", "obstacle_ground_z", "obstacle_ceiling_z",
    "obstacle_clearance", "obstacle_body_occupied", "obstacle_body_free", "obstacle_body_unknown",
    "obstacle_ground_support", "obstacle_ground_median", "obstacle_ground_deviation",
]
ROUTE_PATH_FIELDS = [
    "stamp", "rog_stamp", "phase", "source", "attempt", "point_count", "status",
    "evaluated_count", "min_esdf", "min_point_index", "hard_count",
    "first_hard_index", "first_hard_esdf", "first_hard_type",
]


def finite(value):
    return value is not None and math.isfinite(value)


def stats(values):
    values = [v for v in values if finite(v)]
    if not values:
        return None
    return {
        "min": min(values), "median": statistics.median(values), "max": max(values),
        "samples": len(values),
    }


def rotate(q, x, y, z):
    xx, yy, zz, ww = q.x, q.y, q.z, q.w
    return (
        (1 - 2 * (yy * yy + zz * zz)) * x + 2 * (xx * yy - zz * ww) * y + 2 * (xx * zz + yy * ww) * z,
        2 * (xx * yy + zz * ww) * x + (1 - 2 * (xx * xx + zz * zz)) * y + 2 * (yy * zz - xx * ww) * z,
        2 * (xx * zz - yy * ww) * x + 2 * (yy * zz + xx * ww) * y + (1 - 2 * (xx * xx + yy * yy)) * z,
    )


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def angle_error(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def imu_dynamic_world(msg):
    q = msg.orientation
    gravity_body = (
        2 * (q.x * q.z - q.w * q.y) * 9.81,
        2 * (q.y * q.z + q.w * q.x) * 9.81,
        (1 - 2 * (q.x * q.x + q.y * q.y)) * 9.81,
    )
    acceleration = msg.linear_acceleration
    specific = (
        acceleration.x - gravity_body[0],
        acceleration.y - gravity_body[1],
        acceleration.z - gravity_body[2],
    )
    return rotate(q, *specific)


class CaveExperiment:
    def __init__(self, scenario, thresholds, out, log_path):
        self.scenario = scenario
        self.thresholds = thresholds
        self.out = out
        self.log_path = log_path
        self.nav = BasicNavigator(node_name=f"cave_experiment_{scenario['name']}")
        self.tf_node = Node(f"cave_experiment_{scenario['name']}_tf")
        from rclpy.parameter import Parameter
        sim_time = Parameter("use_sim_time", Parameter.Type.BOOL, True)
        self.nav.set_parameters([sim_time])
        self.tf_node.set_parameters([sim_time])
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self.tf_node, spin_thread=False)
        self.tf_executor = SingleThreadedExecutor()
        self.tf_executor.add_node(self.tf_node)
        self.tf_thread = threading.Thread(
            target=self.tf_executor.spin, name=f"{scenario['name']}_tf_executor", daemon=True)
        self.tf_thread.start()
        self.latest = {}
        self.history = defaultdict(deque)
        self.rows = []
        self.path_rows = []
        self.route_rows = []
        self.route_path_rows = []
        self.gt_trajectory = []
        self.cloud_cache = {}
        self.path_message_counts = Counter()
        self.events = []
        self.opt_stamp = None
        self.cmd_speed = 0.0
        self.phase = "wait"
        self.obstacle_timer = None
        self._make_subscriptions()

    def close(self):
        if self.obstacle_timer is not None:
            self.obstacle_timer.cancel()
        self.tf_executor.shutdown()
        self.tf_thread.join(timeout=2.0)
        if self.tf_thread.is_alive():
            self.nav.get_logger().error("Dedicated TF executor did not stop")
        self.tf_node.destroy_node()
        self.nav.destroy_node()

    def store_message(self, name, msg):
        self.latest[name] = msg
        if name not in ("type", "reason", "occupancy_ratio", "dynamic_mask", "height", "field"):
            return
        history = self.history[name]
        history.append(msg)
        if len(history) > 20:
            history.popleft()

    def synchronized_rog_snapshot(self):
        names = ("type", "reason", "occupancy_ratio", "dynamic_mask", "height", "field")
        if any(not self.history.get(name) for name in names):
            return None
        def stamp(msg):
            return msg.header.stamp.sec, msg.header.stamp.nanosec
        common = set(stamp(msg) for msg in self.history[names[0]])
        for name in names[1:]:
            common.intersection_update(stamp(msg) for msg in self.history[name])
        if not common:
            return None
        selected_stamp = max(common)
        return {
            name: next(msg for msg in reversed(self.history[name]) if stamp(msg) == selected_stamp)
            for name in names
        }

    def _make_subscriptions(self):
        def on_gt(msg):
            self.latest["gt"] = msg
            self.gt_trajectory.append({
                "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                "x": msg.pose.pose.position.x,
                "y": msg.pose.pose.position.y,
                "z": msg.pose.pose.position.z,
            })

        self.nav.create_subscription(Odometry, "/sim/ground_truth/odom", on_gt, 10)
        for name, topic in (
            ("type", "/rog_map/layer_type"),
            ("confidence", "/rog_map/layer_confidence"),
            ("reason", "/rog_map/layer_reason"),
            ("occupancy_ratio", "/rog_map/layer_occupancy_ratio"),
            ("mask", "/rog_map/layer_value"),
            ("dynamic_mask", "/rog_map/layer_value_dynamic"),
        ):
            self.nav.create_subscription(
                OccupancyGrid, topic,
                lambda m, name=name: self.store_message(name, m), qos_profile_sensor_data)
        path_qos = QoSProfile(depth=32)
        path_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        def on_path(msg, source):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            key = (source, stamp)
            attempt = self.path_message_counts[key]
            self.path_message_counts[key] += 1
            for index, pose in enumerate(msg.poses):
                self.path_rows.append({
                    "stamp": stamp, "phase": self.phase, "source": source, "attempt": attempt,
                    "point_index": index, "x": pose.pose.position.x, "y": pose.pose.position.y,
                })
            if source in ("guide", "candidate", "seed_guide", "sparse"):
                self.record_route_cells(msg, source, stamp, attempt)

        for source, topic in (
            ("candidate", "/minco_candidate_path_vis"),
            ("guide", "/astar_path_vis"),
            ("seed_guide", "/minco_seed_guide_path_vis"),
            ("sparse", "/minco_seed_sparse_path_vis"),
            ("candidate_attempt", "/minco_candidate_attempt_path_vis"),
        ):
            self.nav.create_subscription(
                NavPath, topic, lambda m, source=source: on_path(m, source), path_qos)
        self.nav.create_subscription(
            OccupancyGrid, "/global_costmap/costmap_raw",
            lambda m: self.latest.__setitem__("costmap", m), 10)
        for name, topic in (("height", "/rog_map/layer_height_delta"), ("field", "/rog_map/field")):
            self.nav.create_subscription(
                PointCloud2, topic,
                lambda m, name=name: self.store_message(name, m), qos_profile_sensor_data)
        self.tf_node.create_subscription(
            Odometry, "/aft_mapped_to_init", lambda m: self.latest.__setitem__("odom", m),
            qos_profile_sensor_data)
        for name, topic in (("imu_raw", "/sim/imu_raw"), ("imu_filtered", "/sim/imu")):
            self.nav.create_subscription(
                Imu, topic, lambda m, name=name: self.latest.__setitem__(name, m),
                qos_profile_sensor_data)
        from livox_ros_driver2.msg import CustomMsg
        self.nav.create_subscription(
            CustomMsg, "/livox/lidar", lambda m: self.latest.__setitem__("lidar", m),
            qos_profile_sensor_data)
        from ros_interfaces.msg import MpcPositionCommand
        from geometry_msgs.msg import Twist

        def on_opt(msg):
            self.opt_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if msg.command_flag != msg.NORMAL_COMMAND:
                return
            source = ("accepted" if ("candidate_attempt", self.opt_stamp) in self.path_message_counts
                      else "normal_command_unmatched")
            for index, command in enumerate(msg.cmds):
                self.path_rows.append({
                    "stamp": self.opt_stamp, "phase": self.phase, "source": source, "attempt": 0,
                    "point_index": index,
                    "x": command.position.x, "y": command.position.y,
                })

        def on_cmd(msg):
            self.cmd_speed = math.hypot(msg.linear.x, msg.linear.y)

        self.nav.create_subscription(MpcPositionCommand, "/opt_path", on_opt, 10)
        self.nav.create_subscription(Twist, "/cmd_vel_mpc", on_cmd, 10)

    def now(self):
        return self.nav.get_clock().now().nanoseconds * 1e-9

    def transform_map_to_rog(self, x, y):
        try:
            tf = self.tf.lookup_transform("camera_init", "map", Time())
        except Exception:
            return None
        rx, ry, rz = rotate(tf.transform.rotation, x, y, 0.0)
        return (
            rx + tf.transform.translation.x,
            ry + tf.transform.translation.y,
            rz + tf.transform.translation.z,
        )

    def current_est(self, lio=None):
        try:
            query_time = Time()
            if lio is not None:
                query_time = Time(nanoseconds=(
                    lio.header.stamp.sec * 1_000_000_000 + lio.header.stamp.nanosec))
            tf = self.tf.lookup_transform(
                "map", "base_link", query_time, timeout=Duration(nanoseconds=100_000_000))
            return (
                tf.transform.translation.x,
                tf.transform.translation.y,
                tf.transform.translation.z,
                yaw(tf.transform.rotation),
                tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9,
            )
        except Exception:
            return None

    def localization_status(self, est, lio):
        if est is None:
            return math.nan, 0, "EST_UNAVAILABLE"
        if lio is None:
            return math.nan, 0, "LIO_UNAVAILABLE"
        lio_stamp = lio.header.stamp.sec + lio.header.stamp.nanosec * 1e-9
        skew_ms = (est[4] - lio_stamp) * 1000.0
        limit_ms = float(self.thresholds.get("max_tf_lio_skew_ms", 500.0))
        if abs(skew_ms) > limit_ms:
            return skew_ms, 0, "TF_LIO_SKEW"
        return skew_ms, 1, "OK"

    @staticmethod
    def grid_value(msg, x, y):
        if msg is None or msg.info.resolution <= 0.0:
            return None
        ix = math.floor((x - msg.info.origin.position.x) / msg.info.resolution)
        iy = math.floor((y - msg.info.origin.position.y) / msg.info.resolution)
        if ix < 0 or iy < 0 or ix >= msg.info.width or iy >= msg.info.height:
            return None
        return int(msg.data[iy * msg.info.width + ix]) & 0xFF

    def cloud_cell_map(self, name):
        msg = self.latest.get(name)
        grid = self.latest.get("type")
        if msg is None or grid is None or grid.info.resolution <= 0.0:
            return {}
        key = (
            msg.header.stamp.sec, msg.header.stamp.nanosec,
            grid.header.stamp.sec, grid.header.stamp.nanosec,
        )
        cached = self.cloud_cache.get(name)
        if cached is not None and cached[0] == key:
            return cached[1]
        res = grid.info.resolution
        fields = ("x", "y", "z", "intensity")
        if name == "height":
            fields += (
                "ground_z", "ceiling_z", "vertical_clearance",
                "body_occupied", "body_free", "body_unknown",
            )
        cells = {}
        for point in read_points(msg, field_names=fields, skip_nans=False):
            values = [float(v) for v in point]
            px, py = values[0], values[1]
            if not finite(px) or not finite(py):
                continue
            ix = math.floor((px - grid.info.origin.position.x) / res)
            iy = math.floor((py - grid.info.origin.position.y) / res)
            if ix < 0 or iy < 0 or ix >= grid.info.width or iy >= grid.info.height:
                continue
            cx = grid.info.origin.position.x + (ix + 0.5) * res
            cy = grid.info.origin.position.y + (iy + 0.5) * res
            cell = {
                "z": values[2], "intensity": values[3],
                "distance": math.hypot(px - cx, py - cy),
            }
            if name == "height":
                for field_name, value in zip(fields[4:], values[4:]):
                    cell[field_name] = value
            cells[(ix, iy)] = cell
        self.cloud_cache[name] = (key, cells)
        return cells

    def cloud_cell(self, name, x, y):
        grid = self.latest.get("type")
        if grid is None or grid.info.resolution <= 0.0:
            return None
        res = grid.info.resolution
        ix = math.floor((x - grid.info.origin.position.x) / res)
        iy = math.floor((y - grid.info.origin.position.y) / res)
        if ix < 0 or iy < 0 or ix >= grid.info.width or iy >= grid.info.height:
            return None
        return self.cloud_cell_map(name).get((ix, iy))

    def cloud_value(self, name, x, y):
        cell = self.cloud_cell(name, x, y)
        if cell is None or not finite(cell["intensity"]) or not finite(cell["z"]):
            return None, None, None
        return cell["intensity"], cell["z"], cell["distance"]

    def nearest_dynamic_obstacle(self, x, y, max_distance=1.0):
        grid = self.latest.get("dynamic_mask")
        if grid is None or grid.info.resolution <= 0.0:
            return None
        res = grid.info.resolution
        center_x = math.floor((x - grid.info.origin.position.x) / res)
        center_y = math.floor((y - grid.info.origin.position.y) / res)
        radius = math.ceil(max_distance / res)
        best = None
        best_d2 = max_distance * max_distance
        for iy in range(center_y - radius, center_y + radius + 1):
            for ix in range(center_x - radius, center_x + radius + 1):
                if ix < 0 or iy < 0 or ix >= grid.info.width or iy >= grid.info.height:
                    continue
                if (int(grid.data[iy * grid.info.width + ix]) & 0xFF) != 100:
                    continue
                ox = grid.info.origin.position.x + (ix + 0.5) * res
                oy = grid.info.origin.position.y + (iy + 0.5) * res
                d2 = (ox - x) ** 2 + (oy - y) ** 2
                if d2 > best_d2:
                    continue
                best_d2 = d2
                type_value = self.grid_value(self.latest.get("type"), ox, oy)
                reason_value = self.grid_value(self.latest.get("reason"), ox, oy)
                height = self.cloud_cell("height", ox, oy)
                ground_samples = []
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        neighbor = self.cloud_cell("height", ox + dx * res, oy + dy * res)
                        if neighbor is None:
                            continue
                        ground = neighbor.get("ground_z", math.nan)
                        if finite(ground):
                            ground_samples.append(ground)
                ground_median = statistics.median(ground_samples) if ground_samples else math.nan
                ground_z = height.get("ground_z", math.nan) if height else math.nan
                best = {
                    "x": ox, "y": oy, "distance": math.sqrt(d2),
                    "type": TYPE_NAMES.get(type_value, str(type_value)),
                    "reason": REASON_NAMES.get(reason_value, str(reason_value)),
                    "height_delta": height["intensity"] if height else math.nan,
                    "occupied_z_max": height["z"] if height else math.nan,
                    "occupancy_ratio": self.grid_value(
                        self.latest.get("occupancy_ratio"), ox, oy),
                    "ground_z": ground_z,
                    "ceiling_z": height.get("ceiling_z", math.nan) if height else math.nan,
                    "clearance": height.get("vertical_clearance", math.nan) if height else math.nan,
                    "body_occupied": height.get("body_occupied", math.nan) if height else math.nan,
                    "body_free": height.get("body_free", math.nan) if height else math.nan,
                    "body_unknown": height.get("body_unknown", math.nan) if height else math.nan,
                    "ground_support": len(ground_samples),
                    "ground_median": ground_median,
                    "ground_deviation": abs(ground_z - ground_median) if ground_samples else math.nan,
                }
        return best

    def record_route_cells(self, msg, source, stamp, attempt):
        path_summary = {
            "stamp": stamp, "rog_stamp": math.nan, "phase": self.phase,
            "source": source, "attempt": attempt, "point_count": len(msg.poses),
            "status": "OK", "evaluated_count": 0, "min_esdf": math.nan,
            "min_point_index": math.nan, "hard_count": 0,
            "first_hard_index": math.nan, "first_hard_esdf": math.nan,
            "first_hard_type": "",
        }
        snapshot = self.synchronized_rog_snapshot()
        if snapshot is None:
            path_summary["status"] = "NO_SNAPSHOT"
            self.route_path_rows.append(path_summary)
            return
        self.latest.update(snapshot)
        self.cloud_cache.clear()
        rog_stamp_msg = snapshot["type"].header.stamp
        rog_stamp = rog_stamp_msg.sec + rog_stamp_msg.nanosec * 1e-9
        path_summary["rog_stamp"] = rog_stamp
        try:
            tf = self.tf.lookup_transform("camera_init", "map", Time())
        except Exception:
            path_summary["status"] = "NO_TF"
            self.route_path_rows.append(path_summary)
            return
        collision = float(self.thresholds["collision_dist"])
        translation = tf.transform.translation
        for index, pose in enumerate(msg.poses):
            map_x = pose.pose.position.x
            map_y = pose.pose.position.y
            rx, ry, _ = rotate(
                tf.transform.rotation, map_x, map_y, 0.0)
            rx += translation.x
            ry += translation.y
            field = self.cloud_cell("field", rx, ry)
            esdf = field["intensity"] if field is not None else math.nan
            type_value = self.grid_value(self.latest.get("type"), rx, ry)
            global_cost = self.grid_value(self.latest.get("costmap"), map_x, map_y)
            if field is not None or type_value is not None:
                path_summary["evaluated_count"] += 1
            if finite(esdf) and (not finite(path_summary["min_esdf"]) or
                                 esdf < path_summary["min_esdf"]):
                path_summary["min_esdf"] = esdf
                path_summary["min_point_index"] = index
            hard = ((finite(esdf) and esdf < collision) or type_value == 100 or
                    (global_cost is not None and global_cost >= 253))
            if not hard:
                continue
            if path_summary["hard_count"] == 0:
                path_summary["first_hard_index"] = index
                path_summary["first_hard_esdf"] = esdf
                path_summary["first_hard_type"] = TYPE_NAMES.get(type_value, str(type_value))
            path_summary["hard_count"] += 1
            height = self.cloud_cell("height", rx, ry)
            reason_value = self.grid_value(self.latest.get("reason"), rx, ry)
            row = {
                "stamp": stamp, "rog_stamp": rog_stamp,
                "phase": self.phase, "source": source, "attempt": attempt,
                "point_index": index, "map_x": map_x, "map_y": map_y,
                "rog_x": rx, "rog_y": ry, "esdf": esdf, "global_cost": global_cost,
                "rog_type": TYPE_NAMES.get(type_value, str(type_value)),
                "rog_reason": REASON_NAMES.get(reason_value, str(reason_value)),
                "rog_occupancy_ratio": self.grid_value(
                    self.latest.get("occupancy_ratio"), rx, ry),
                "height_delta": math.nan, "occupied_z_max": math.nan,
                "ground_z": math.nan, "ceiling_z": math.nan,
                "vertical_clearance": math.nan, "body_occupied": math.nan,
                "body_free": math.nan, "body_unknown": math.nan,
                "obstacle_x": math.nan, "obstacle_y": math.nan,
                "obstacle_distance": math.nan, "obstacle_type": "None",
                "obstacle_reason": "None", "obstacle_height_delta": math.nan,
                "obstacle_ground_z": math.nan, "obstacle_ceiling_z": math.nan,
                "obstacle_clearance": math.nan, "obstacle_body_occupied": math.nan,
                "obstacle_body_free": math.nan, "obstacle_body_unknown": math.nan,
                "obstacle_ground_support": math.nan, "obstacle_ground_median": math.nan,
                "obstacle_ground_deviation": math.nan,
            }
            if height is not None:
                row.update({
                    "height_delta": height["intensity"], "occupied_z_max": height["z"],
                    "ground_z": height.get("ground_z", math.nan),
                    "ceiling_z": height.get("ceiling_z", math.nan),
                    "vertical_clearance": height.get("vertical_clearance", math.nan),
                    "body_occupied": height.get("body_occupied", math.nan),
                    "body_free": height.get("body_free", math.nan),
                    "body_unknown": height.get("body_unknown", math.nan),
                })
            obstacle = self.nearest_dynamic_obstacle(rx, ry)
            if obstacle is not None:
                row.update({
                    "obstacle_x": obstacle["x"], "obstacle_y": obstacle["y"],
                    "obstacle_distance": obstacle["distance"],
                    "obstacle_type": obstacle["type"], "obstacle_reason": obstacle["reason"],
                    "obstacle_height_delta": obstacle["height_delta"],
                    "obstacle_ground_z": obstacle["ground_z"],
                    "obstacle_ceiling_z": obstacle["ceiling_z"],
                    "obstacle_clearance": obstacle["clearance"],
                    "obstacle_body_occupied": obstacle["body_occupied"],
                    "obstacle_body_free": obstacle["body_free"],
                    "obstacle_body_unknown": obstacle["body_unknown"],
                    "obstacle_ground_support": obstacle["ground_support"],
                    "obstacle_ground_median": obstacle["ground_median"],
                    "obstacle_ground_deviation": obstacle["ground_deviation"],
                })
            self.route_rows.append(row)
        if path_summary["evaluated_count"] == 0:
            path_summary["status"] = "NO_MAP_DATA"
        self.route_path_rows.append(path_summary)

    def sample(self, phase):
        if "gt" not in self.latest or "type" not in self.latest:
            return
        now = self.now()
        gt_msg = self.latest["gt"]
        gt = gt_msg.pose.pose.position
        gt_yaw = yaw(gt_msg.pose.pose.orientation)
        gt_speed = math.hypot(gt_msg.twist.twist.linear.x, gt_msg.twist.twist.linear.y)
        lio = self.latest.get("odom")
        est = self.current_est(lio)
        skew_ms, localization_valid, localization_reason = self.localization_status(est, lio)
        anchor_error = math.hypot(est[0] - gt.x, est[1] - gt.y) if est and localization_valid else math.nan
        lio_stamp_sec = (
            lio.header.stamp.sec + lio.header.stamp.nanosec * 1e-9 if lio else math.nan)
        lio_yaw = yaw(lio.pose.pose.orientation) if lio else math.nan
        lio_yaw_error = angle_error(lio_yaw, gt_yaw) if lio else math.nan
        lio_speed = math.hypot(lio.twist.twist.linear.x, lio.twist.twist.linear.y) if lio else math.nan
        field_stamp = self.latest.get("field").header.stamp if "field" in self.latest else None
        field_age = (
            (now - field_stamp.sec - field_stamp.nanosec * 1e-9) * 1000.0
            if field_stamp else math.nan
        )
        lidar = self.latest.get("lidar")
        lidar_stamp = lidar.header.stamp if lidar else None
        lidar_age = (
            (now - lidar_stamp.sec - lidar_stamp.nanosec * 1e-9) * 1000.0
            if lidar_stamp else math.nan
        )
        imu_filtered = self.latest.get("imu_filtered")
        imu_stamp = imu_filtered.header.stamp if imu_filtered else None
        imu_age = (
            (now - imu_stamp.sec - imu_stamp.nanosec * 1e-9) * 1000.0
            if imu_stamp else math.nan
        )
        raw_dynamic = imu_dynamic_world(self.latest["imu_raw"]) if "imu_raw" in self.latest else (math.nan,) * 3
        filtered_dynamic = imu_dynamic_world(imu_filtered) if imu_filtered else (math.nan,) * 3
        for probe, xy in self.scenario["probes"].items():
            map_x, map_y = map(float, xy)
            rog = self.transform_map_to_rog(map_x, map_y)
            row = {key: math.nan for key in FIELDS}
            row.update({
                "stamp": now, "phase": phase, "probe": probe,
                "map_x": map_x, "map_y": map_y,
                "gt_x": gt.x, "gt_y": gt.y, "gt_z": gt.z,
                "gt_yaw": gt_yaw, "gt_speed": gt_speed,
                "est_x": est[0] if est else math.nan,
                "est_y": est[1] if est else math.nan,
                "est_z": est[2] if est else math.nan,
                "est_yaw": est[3] if est else math.nan,
                "est_stamp": est[4] if est else math.nan,
                "lio_yaw": lio_yaw, "lio_stamp": lio_stamp_sec,
                "tf_lio_skew_ms": skew_ms,
                "localization_valid": localization_valid,
                "localization_invalid_reason": localization_reason,
                "lio_yaw_error": lio_yaw_error, "lio_speed": lio_speed,
                "anchor_error": anchor_error,
                "yaw_error": angle_error(est[3], gt_yaw) if est and localization_valid else math.nan,
                "lidar_points": len(lidar.points) if lidar else math.nan,
                "lidar_offset_max": max((p.offset_time for p in lidar.points), default=0) if lidar else math.nan,
                "lidar_age_ms": lidar_age,
                "imu_raw_dyn_x": raw_dynamic[0], "imu_raw_dyn_y": raw_dynamic[1],
                "imu_raw_dyn_z": raw_dynamic[2],
                "imu_filtered_dyn_x": filtered_dynamic[0],
                "imu_filtered_dyn_y": filtered_dynamic[1],
                "imu_filtered_dyn_z": filtered_dynamic[2],
                "imu_raw_gyro_norm": math.hypot(
                    self.latest["imu_raw"].angular_velocity.x,
                    self.latest["imu_raw"].angular_velocity.y,
                    self.latest["imu_raw"].angular_velocity.z,
                ) if "imu_raw" in self.latest else math.nan,
                "imu_filtered_gyro_norm": math.hypot(
                    imu_filtered.angular_velocity.x,
                    imu_filtered.angular_velocity.y,
                    imu_filtered.angular_velocity.z,
                ) if imu_filtered else math.nan,
                "imu_age_ms": imu_age,
                "opt_path_age": now - self.opt_stamp if self.opt_stamp is not None else math.nan,
                "cmd_speed": self.cmd_speed,
                "field_age_ms": field_age,
                "global_cost": self.grid_value(self.latest.get("costmap"), map_x, map_y),
            })
            if rog is not None:
                rx, ry, _ = rog
                rog_messages = [self.latest.get(name) for name in (
                    "type", "reason", "occupancy_ratio", "dynamic_mask", "height", "field")]
                rog_stamps = {
                    (msg.header.stamp.sec, msg.header.stamp.nanosec)
                    for msg in rog_messages if msg is not None
                }
                row["rog_stamp"] = (
                    field_stamp.sec + field_stamp.nanosec * 1e-9 if field_stamp else math.nan)
                row["rog_synchronized"] = int(
                    all(msg is not None for msg in rog_messages) and len(rog_stamps) == 1)
                type_value = self.grid_value(self.latest.get("type"), rx, ry)
                reason_value = self.grid_value(self.latest.get("reason"), rx, ry)
                occupancy_ratio = self.grid_value(self.latest.get("occupancy_ratio"), rx, ry)
                row.update({
                    "rog_x": rx, "rog_y": ry,
                    "rog_type": TYPE_NAMES.get(type_value, str(type_value)),
                    "rog_reason": REASON_NAMES.get(reason_value, str(reason_value)),
                    "rog_confidence": self.grid_value(self.latest.get("confidence"), rx, ry),
                    "rog_occupancy_ratio": occupancy_ratio,
                    "rog_mask_occupied": self.grid_value(self.latest.get("mask"), rx, ry),
                })
                height_cell = self.cloud_cell("height", rx, ry)
                height, z_max, _ = self.cloud_value("height", rx, ry)
                esdf, _, _ = self.cloud_value("field", rx, ry)
                row["height_delta"] = height if height is not None else math.nan
                row["occupied_z_max"] = z_max if z_max is not None else math.nan
                if height_cell is not None:
                    for field_name in (
                            "ground_z", "ceiling_z", "vertical_clearance",
                            "body_occupied", "body_free", "body_unknown"):
                        row[field_name] = height_cell.get(field_name, math.nan)
                row["esdf"] = esdf if esdf is not None else math.nan
                if row["rog_synchronized"]:
                    obstacle = self.nearest_dynamic_obstacle(rx, ry)
                    if obstacle is not None:
                        row.update({
                            "obstacle_x": obstacle["x"], "obstacle_y": obstacle["y"],
                            "obstacle_distance": obstacle["distance"],
                            "obstacle_type": obstacle["type"],
                            "obstacle_reason": obstacle["reason"],
                            "obstacle_height_delta": obstacle["height_delta"],
                            "obstacle_z_min": obstacle["occupied_z_max"] - obstacle["height_delta"],
                            "obstacle_z_max": obstacle["occupied_z_max"],
                            "obstacle_occupancy_ratio": obstacle["occupancy_ratio"],
                            "obstacle_ground_z": obstacle["ground_z"],
                            "obstacle_ceiling_z": obstacle["ceiling_z"],
                            "obstacle_clearance": obstacle["clearance"],
                            "obstacle_body_occupied": obstacle["body_occupied"],
                            "obstacle_body_free": obstacle["body_free"],
                            "obstacle_body_unknown": obstacle["body_unknown"],
                            "obstacle_ground_support": obstacle["ground_support"],
                            "obstacle_ground_median": obstacle["ground_median"],
                            "obstacle_ground_deviation": obstacle["ground_deviation"],
                        })
            self.rows.append(row)

    def spawn_gazebo_obstacle(self):
        config = self.scenario.get("gazebo_obstacle")
        if not config:
            return
        name = config.get("name", "eval_dynamic_box")
        world = config.get("world", "default")
        x, y, z = (float(v) for v in config["xyz"])
        sx, sy, sz = (float(v) for v in config.get("size", [0.6, 0.6, 1.0]))
        sdf = (
            '<sdf version="1.6">'
            f'<model name="{name}"><static>true</static>'
            f'<pose>{x} {y} {z} 0 0 0</pose><link name="link">'
            f'<collision name="collision"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
            f'<visual name="visual"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></visual>'
            '</link></model></sdf>')
        request = f"sdf: '{sdf}'"
        result = subprocess.run([
            "ign", "service", "-s", f"/world/{world}/create",
            "--reqtype", "ignition.msgs.EntityFactory", "--reptype", "ignition.msgs.Boolean",
            "--timeout", "3000", "--req", request,
        ], capture_output=True, text=True, timeout=5.0, check=False)
        self.events.append({
            "event": "obstacle_spawn", "stamp": self.now(), "name": name,
            "xyz": [x, y, z], "returncode": result.returncode, "output": result.stdout.strip(),
        })
        if result.returncode != 0 or "true" not in result.stdout.lower():
            raise RuntimeError(f"Gazebo obstacle spawn failed: {result.stdout} {result.stderr}")

        if "move_to" in config:
            def move():
                mx, my, mz = (float(v) for v in config["move_to"])
                move_request = (
                    f'name: "{name}" position: {{x: {mx}, y: {my}, z: {mz}}}')
                moved = subprocess.run([
                    "ign", "service", "-s", f"/world/{world}/set_pose",
                    "--reqtype", "ignition.msgs.Pose", "--reptype", "ignition.msgs.Boolean",
                    "--timeout", "3000", "--req", move_request,
                ], capture_output=True, text=True, timeout=5.0, check=False)
                self.events.append({
                    "event": "obstacle_move", "stamp": self.now(), "name": name,
                    "xyz": [mx, my, mz], "returncode": moved.returncode,
                    "output": moved.stdout.strip(),
                })

            self.obstacle_timer = threading.Timer(float(config.get("move_delay_sec", 3.0)), move)
            self.obstacle_timer.daemon = True
            self.obstacle_timer.start()

    def wait_ready(self, timeout=45.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.nav, timeout_sec=0.05)
            if all(key in self.latest for key in ("gt", "type", "field", "odom")):
                est = self.current_est(self.latest["odom"])
                if self.localization_status(est, self.latest["odom"])[1]:
                    return True
        return False

    def run(self):
        if not self.wait_ready():
            raise RuntimeError(f"GT/TF/ROG did not become ready; received={sorted(self.latest)}")
        start = time.monotonic()
        last_sample = 0.0
        observe_sec = float(self.scenario.get("observe_sec", 10.0))
        goal_sent = False
        goal_start = None
        action_status = "NOT_SENT"
        while True:
            rclpy.spin_once(self.nav, timeout_sec=0.02)
            now_mono = time.monotonic()
            if now_mono - last_sample >= 0.5:
                self.sample(self.phase)
                last_sample = now_mono
            if self.phase == "wait":
                self.phase = "observe"
                start = now_mono
            elif self.phase == "observe" and now_mono - start >= observe_sec:
                goal = self.scenario.get("goal")
                if not goal:
                    action_status = "NOT_CONFIGURED"
                    break
                pose = PoseStamped()
                pose.header.frame_id = "map"
                pose.header.stamp = self.nav.get_clock().now().to_msg()
                pose.pose.position.x = float(goal["xy"][0])
                pose.pose.position.y = float(goal["xy"][1])
                pose.pose.orientation.w = 1.0
                self.nav.goToPose(pose)
                goal_start = now_mono
                self.phase = "goal"
                self.events.append({"event": "goal_sent", "stamp": self.now(), "label": goal["label"]})
                self.spawn_gazebo_obstacle()
            elif self.phase == "goal":
                if self.nav.isTaskComplete():
                    result = self.nav.getResult()
                    action_status = result.name if isinstance(result, TaskResult) else str(result)
                    self.events.append({"event": "action_end", "stamp": self.now(), "status": action_status})
                    break
                if now_mono - goal_start >= float(self.scenario.get("goal_timeout_sec", 25.0)):
                    self.nav.cancelTask()
                    action_status = "TIMEOUT"
                    self.events.append({"event": "action_timeout", "stamp": self.now()})
                    break
        self.sample("final")
        return action_status

    def finish(self, action_status):
        self.out.mkdir(parents=True, exist_ok=True)
        with (self.out / "samples.csv").open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerows(self.rows)
        with (self.out / "gt_trajectory.csv").open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=["stamp", "x", "y", "z"])
            writer.writeheader()
            writer.writerows(self.gt_trajectory)
        with (self.out / "paths.csv").open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=PATH_FIELDS)
            writer.writeheader()
            writer.writerows(self.path_rows)
        with (self.out / "route_cells.csv").open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=ROUTE_FIELDS)
            writer.writeheader()
            writer.writerows(self.route_rows)
        with (self.out / "route_path_summary.csv").open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=ROUTE_PATH_FIELDS)
            writer.writeheader()
            writer.writerows(self.route_path_rows)
        gate_configs = SPEC.get("hole_gates", {})
        crossing_options = SPEC.get("hole_crossing", {})
        crossings, crossing_summary = evaluate_hole_crossings(
            self.gt_trajectory, gate_configs,
            max_time_gap=float(crossing_options.get("max_time_gap", 1.0)),
            max_abs_z=float(crossing_options.get("max_abs_z", 2.0)))
        crossing_document = write_hole_crossing_outputs(
            self.out, crossings, crossing_summary, gate_configs)
        log_text = ""
        if self.log_path and Path(self.log_path).is_file():
            log_text = Path(self.log_path).read_text(encoding="utf-8", errors="ignore")
        summary = self.summarize(action_status, log_text, crossing_document)
        (self.out / "summary.json").write_text(
            json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=True), encoding="utf-8")
        self.write_report(summary)
        return summary

    def summarize(self, action_status, log_text, crossing_document):
        probes = {}
        for probe in self.scenario["probes"]:
            rows = [r for r in self.rows if r["probe"] == probe]
            occupied_rows = [r for r in rows if r["rog_type"] == "OCCUPIED"]
            type_counts = Counter(str(r["rog_type"]) for r in rows)
            occupied_reason_counts = Counter(str(r["rog_reason"]) for r in occupied_rows)
            esdf_values = [r["esdf"] for r in rows if finite(r["esdf"])]
            collision = float(self.thresholds["collision_dist"])
            clearance_blocked = sum(
                r["rog_type"] in ("FREE", "PASSABLE") and finite(r["esdf"]) and r["esdf"] < collision
                for r in rows)
            if type_counts.get("OCCUPIED"):
                observation = "存在运行时 OCCUPIED 样本"
            elif clearance_blocked:
                observation = "分类放行，但存在 ESDF 净距不足"
            elif rows and all(r["rog_type"] in ("FREE", "PASSABLE") for r in rows):
                observation = "分类持续放行，且未观察到 ESDF 低于门限"
            else:
                observation = "数据不足或存在 UNKNOWN/越界样本"
            probes[probe] = {
                "type_counts": dict(type_counts),
                "occupied_reason_counts": dict(occupied_reason_counts),
                "height_delta": stats([r["height_delta"] for r in rows]),
                "occupied_height_delta": stats([r["height_delta"] for r in occupied_rows]),
                "occupied_occupancy_ratio": stats([r["rog_occupancy_ratio"] for r in occupied_rows]),
                "occupied_esdf": stats([r["esdf"] for r in occupied_rows]),
                "esdf": stats(esdf_values),
                "confidence": stats([r["rog_confidence"] for r in rows]),
                "global_cost": stats([r["global_cost"] for r in rows]),
                "clearance_blocked_samples": clearance_blocked,
                "observation": observation,
            }
        invalid_rows = [row for row in self.rows if not row["localization_valid"]]
        localization_valid = bool(self.rows) and not invalid_rows
        skew_values = [abs(row["tf_lio_skew_ms"]) for row in self.rows if finite(row["tf_lio_skew_ms"])]
        return {
            "scenario": self.scenario["name"],
            "question": SPEC.get("question", ""),
            "row_count": len(self.rows),
            "path_counts": dict(Counter(r["source"] for r in self.path_rows)),
            "route_cell_counts": dict(Counter(r["source"] for r in self.route_rows)),
            "topics_received": sorted(self.latest),
            "action_status": action_status,
            "hole_crossing": crossing_document,
            "gt_trajectory_samples": len(self.gt_trajectory),
            "localization_valid": localization_valid,
            "localization_invalid_samples": len(invalid_rows),
            "localization_invalid_reasons": dict(Counter(
                row["localization_invalid_reason"] for row in invalid_rows)),
            "max_abs_tf_lio_skew_ms": max(skew_values) if skew_values else None,
            "anchor_error": stats([r["anchor_error"] for r in self.rows]) if localization_valid else None,
            "gt_z": stats([r["gt_z"] for r in self.rows]),
            "probes": probes,
            "log_counts": {
                "smac_open_exhausted": log_text.count("open set exhausted"),
                "smac_not_traversable": log_text.count("not traversable"),
                "odom_timeout": log_text.count("Odom timeout"),
                "trajectory_validation_failed": log_text.count("Trajectory validation failed"),
                "rog_query_failed": log_text.count("Trajectory safety query failed"),
                "process_died": log_text.count("process has died"),
            },
            "events": self.events,
        }

    def write_report(self, summary):
        lines = [
            f"# 洞穴实验报告：{summary['scenario']}", "",
            f"问题：{summary['question']}", "",
            "本报告评估数据采集与分类证据，不把 action 成功单独视为物理过洞。", "",
            f"- 动作状态：`{summary['action_status']}`（仅诊断上下文）",
            f"- 样本行数：{summary['row_count']}",
            f"- 定位数据：`{'VALID' if summary['localization_valid'] else 'INVALID'}`；"
            f"无效样本 {summary['localization_invalid_samples']}；原因 "
            f"`{json.dumps(summary['localization_invalid_reasons'], ensure_ascii=False)}`",
            f"- 已收到话题：`{', '.join(summary['topics_received'])}`", "",
            "| 探针 | 分类计数 | OCCUPIED 判因 | H 中位数(m) | ESDF min/median/max(m) | 放行但净距不足样本 | 观察结论 |",
            "|---|---|---|---:|---|---:|---|",
        ]
        for name, data in summary["probes"].items():
            h = data["height_delta"]["median"] if data["height_delta"] else math.nan
            e = data["esdf"]
            esdf = f"{e['min']:.3f}/{e['median']:.3f}/{e['max']:.3f}" if e else "无数据"
            reasons = json.dumps(data["occupied_reason_counts"], ensure_ascii=False)
            lines.append(
                f"| {name} | `{json.dumps(data['type_counts'], ensure_ascii=False)}` | `{reasons}` | "
                f"{h:.3f} | {esdf} | {data['clearance_blocked_samples']} | {data['observation']} |")
        lines.extend([
            "", "## 洞口穿越（GZ 真值）", "",
            "完整穿越要求依次穿过入口确认面、洞口门线和出口确认面，且交点均在门线宽度内。", "",
            "| 洞 | 入口穿越 正/反 | 完整穿越 正/反 | 进入后退回 | 首次门线穿越时间(s) |",
            "|---|---:|---:|---:|---:|",
        ])
        for name, data in summary["hole_crossing"]["holes"].items():
            first = data["first_crossing"]
            first_stamp = f"{first['gate_stamp']:.3f}" if first else "—"
            lines.append(
                f"| {name} | {data['forward']['entries']}/{data['reverse']['entries']} | "
                f"{data['forward']['crossings']}/{data['reverse']['crossings']} | "
                f"{data['forward']['aborted_entries'] + data['reverse']['aborted_entries']} | {first_stamp} |")
        lines.extend(["", "## 运行健康与日志", "", "```json", json.dumps({
            "localization_valid": summary["localization_valid"],
            "localization_invalid_samples": summary["localization_invalid_samples"],
            "max_abs_tf_lio_skew_ms": summary["max_abs_tf_lio_skew_ms"],
            "anchor_error": summary["anchor_error"],
            "gt_z": summary["gt_z"],
            "log_counts": summary["log_counts"],
        }, ensure_ascii=False, indent=2, allow_nan=True), "```", ""])
        (self.out / "report.md").write_text("\n".join(lines), encoding="utf-8")


def main():
    global SPEC
    parser = argparse.ArgumentParser()
    parser.add_argument("--spec", required=True)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--log", default="")
    args = parser.parse_args()
    SPEC = yaml.safe_load(Path(args.spec).read_text(encoding="utf-8"))
    scenario = next((s for s in SPEC["scenarios"] if s["name"] == args.scenario), None)
    if scenario is None:
        raise SystemExit(f"unknown scenario: {args.scenario}")
    rclpy.init()
    experiment = CaveExperiment(scenario, SPEC["thresholds"], Path(args.out), args.log)
    try:
        action_status = experiment.run()
        summary = experiment.finish(action_status)
        print(json.dumps({
            "scenario": summary["scenario"], "action_status": action_status,
            "rows": summary["row_count"], "out": args.out,
        }, ensure_ascii=False))
        print(f"EXPERIMENT_COMPLETE report={Path(args.out) / 'report.md'}")
    finally:
        experiment.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
