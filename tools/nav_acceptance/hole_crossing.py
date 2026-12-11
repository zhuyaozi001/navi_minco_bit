#!/usr/bin/env python3

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import yaml

CROSSING_FIELDS = [
    "hole", "direction", "entry_stamp", "gate_stamp", "exit_stamp",
    "entry_x", "entry_y", "gate_x", "gate_y", "exit_x", "exit_y",
]


def finite_point(point):
    return all(math.isfinite(float(point[key])) for key in ("stamp", "x", "y", "z"))


def interpolate(first, second, plane):
    fraction = (plane - first["s"]) / (second["s"] - first["s"])
    return {
        "stamp": first["stamp"] + fraction * (second["stamp"] - first["stamp"]),
        "x": first["x"] + fraction * (second["x"] - first["x"]),
        "y": first["y"] + fraction * (second["y"] - first["y"]),
        "s": plane,
        "q": first["q"] + fraction * (second["q"] - first["q"]),
    }


class DirectedGateTracker:
    def __init__(self, hole, gate, direction):
        self.hole = hole
        self.direction = direction
        sign = 1.0 if direction == "forward" else -1.0
        center_x, center_y = (float(value) for value in gate["center"])
        normal_x, normal_y = (float(value) for value in gate["normal_xy"])
        norm = math.hypot(normal_x, normal_y)
        if norm <= 0.0:
            raise ValueError(f"{hole}: gate normal must be nonzero")
        self.center_x = center_x
        self.center_y = center_y
        self.normal_x = sign * normal_x / norm
        self.normal_y = sign * normal_y / norm
        self.tangent_x = -self.normal_y
        self.tangent_y = self.normal_x
        self.half_length = float(gate["half_length"])
        self.confirm_distance = float(gate["confirm_distance"])
        if self.half_length <= 0.0 or self.confirm_distance <= 0.0:
            raise ValueError(f"{hole}: gate dimensions must be positive")
        self.previous = None
        self.stage = 0
        self.entry = None
        self.gate = None
        self.crossings = []
        self.entries = 0
        self.aborted_entries = 0
        self.outside_gate_crossings = 0
        self.closest_approach = math.inf

    def project(self, point):
        dx = float(point["x"]) - self.center_x
        dy = float(point["y"]) - self.center_y
        self.closest_approach = min(self.closest_approach, math.hypot(dx, dy))
        return {
            "stamp": float(point["stamp"]),
            "x": float(point["x"]),
            "y": float(point["y"]),
            "s": dx * self.normal_x + dy * self.normal_y,
            "q": dx * self.tangent_x + dy * self.tangent_y,
        }

    def reset(self, aborted=False):
        if aborted and self.stage in (1, 2):
            self.aborted_entries += 1
        self.previous = None
        self.stage = 0
        self.entry = None
        self.gate = None

    def update(self, point, max_time_gap, max_abs_z):
        if not finite_point(point) or abs(float(point["z"])) > max_abs_z:
            self.reset(aborted=True)
            return
        current = self.project(point)
        if self.previous is None:
            self.previous = current
            return
        if current["stamp"] < self.previous["stamp"] or current["stamp"] - self.previous["stamp"] > max_time_gap:
            self.reset(aborted=True)
            self.previous = current
            return
        first = self.previous
        second = current
        self.previous = current
        if second["s"] < first["s"]:
            if self.stage and second["s"] < -self.confirm_distance:
                self.reset(aborted=True)
                self.previous = second
            return
        if second["s"] == first["s"]:
            return

        while self.stage < 3:
            plane = (-self.confirm_distance, 0.0, self.confirm_distance)[self.stage]
            if first["s"] >= plane:
                break
            if second["s"] < plane:
                break
            crossing = interpolate(first, second, plane)
            if abs(crossing["q"]) > self.half_length:
                if self.stage == 1:
                    self.outside_gate_crossings += 1
                    self.reset(aborted=True)
                    self.previous = second
                break
            if self.stage == 0:
                self.entry = crossing
                self.entries += 1
                self.stage = 1
            elif self.stage == 1:
                self.gate = crossing
                self.stage = 2
            else:
                self.crossings.append({
                    "hole": self.hole,
                    "direction": self.direction,
                    "entry_stamp": self.entry["stamp"],
                    "gate_stamp": self.gate["stamp"],
                    "exit_stamp": crossing["stamp"],
                    "entry_x": self.entry["x"],
                    "entry_y": self.entry["y"],
                    "gate_x": self.gate["x"],
                    "gate_y": self.gate["y"],
                    "exit_x": crossing["x"],
                    "exit_y": crossing["y"],
                })
                self.reset()
                self.previous = second
            first = crossing

    def result(self):
        return {
            "entries": self.entries,
            "crossings": len(self.crossings),
            "incomplete_entry_at_end": int(self.stage in (1, 2)),
            "aborted_entries": self.aborted_entries,
            "outside_gate_crossings": self.outside_gate_crossings,
            "closest_approach": self.closest_approach if math.isfinite(self.closest_approach) else None,
        }


def evaluate_hole_crossings(trajectory, gate_configs, max_time_gap=1.0, max_abs_z=2.0):
    trackers = {}
    for hole, config in gate_configs.items():
        for direction in ("forward", "reverse"):
            trackers[(hole, direction)] = DirectedGateTracker(hole, config, direction)
    for point in trajectory:
        for tracker in trackers.values():
            tracker.update(point, max_time_gap=max_time_gap, max_abs_z=max_abs_z)
    crossings = []
    for tracker in trackers.values():
        crossings.extend(tracker.crossings)
    crossings.sort(key=lambda event: event["gate_stamp"])
    summary = {}
    for hole in gate_configs:
        forward = trackers[(hole, "forward")].result()
        reverse = trackers[(hole, "reverse")].result()
        hole_events = [event for event in crossings if event["hole"] == hole]
        summary[hole] = {
            "crossed": bool(hole_events),
            "crossing_count": len(hole_events),
            "forward": forward,
            "reverse": reverse,
            "first_crossing": hole_events[0] if hole_events else None,
        }
    return crossings, summary


def load_trajectory(path):
    trajectory = []
    seen = set()
    with Path(path).open(newline="", encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            try:
                point = {
                    "stamp": float(row["stamp"]),
                    "x": float(row["gt_x"] if "gt_x" in row else row["x"]),
                    "y": float(row["gt_y"] if "gt_y" in row else row["y"]),
                    "z": float(row["gt_z"] if "gt_z" in row else row["z"]),
                }
            except (KeyError, TypeError, ValueError):
                continue
            key = (point["stamp"], point["x"], point["y"], point["z"])
            if key not in seen:
                seen.add(key)
                trajectory.append(point)
    trajectory.sort(key=lambda point: point["stamp"])
    return trajectory


def write_hole_crossing_outputs(out, crossings, summary, gate_configs):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    with (out / "hole_crossings.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=CROSSING_FIELDS)
        writer.writeheader()
        writer.writerows(crossings)
    document = {
        "status": "EVALUATED" if gate_configs else "NOT_CONFIGURED",
        "criterion": "entry_plane -> gate_plane -> exit_plane; all intersections inside gate half_length",
        "gates": gate_configs,
        "holes": summary,
    }
    (out / "hole_crossing_summary.json").write_text(
        json.dumps(document, ensure_ascii=False, indent=2, allow_nan=True) + "\n", encoding="utf-8")
    return document


def main():
    parser = argparse.ArgumentParser(description="Evaluate physical hole crossings from Gazebo truth")
    parser.add_argument("--spec", required=True)
    parser.add_argument("--trajectory", required=True, help="samples.csv or gt_trajectory.csv")
    parser.add_argument("--out", required=True)
    parser.add_argument("--max-time-gap", type=float, default=1.0)
    parser.add_argument("--max-abs-z", type=float, default=2.0)
    args = parser.parse_args()
    spec = yaml.safe_load(Path(args.spec).read_text(encoding="utf-8"))
    gates = spec.get("hole_gates", {})
    trajectory = load_trajectory(args.trajectory)
    crossings, summary = evaluate_hole_crossings(
        trajectory, gates, max_time_gap=args.max_time_gap, max_abs_z=args.max_abs_z)
    document = write_hole_crossing_outputs(args.out, crossings, summary, gates)
    print(json.dumps({
        "trajectory_samples": len(trajectory),
        "crossings": len(crossings),
        "holes": {hole: data["crossing_count"] for hole, data in summary.items()},
        "out": args.out,
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
