#!/usr/bin/env python3

from __future__ import annotations

import argparse
import hashlib
import json
import math
import random
from collections import defaultdict
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

ROOT = Path(__file__).resolve().parents[2]
FOUR_CONNECTED = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=np.uint8)


def resolve(path):
    candidate = Path(path)
    return candidate if candidate.is_absolute() else ROOT / candidate


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


class StaticSamplingMap:
    def __init__(self, map_path, nav2_path):
        self.map_path = resolve(map_path)
        self.nav2_path = resolve(nav2_path)
        metadata = yaml.safe_load(self.map_path.read_text(encoding="utf-8"))
        self.metadata = metadata
        self.resolution = float(metadata["resolution"])
        self.origin_x = float(metadata["origin"][0])
        self.origin_y = float(metadata["origin"][1])
        if float(metadata["origin"][2]) != 0.0:
            raise ValueError("map origin yaw must be zero")
        if metadata.get("mode", "trinary") != "trinary":
            raise ValueError("only trinary maps are supported")
        image_path = self.map_path.parent / metadata["image"]
        self.image_path = image_path
        pixels = np.asarray(Image.open(image_path))
        if pixels.ndim != 2:
            raise ValueError("map image must be single-channel")
        self.height, self.width = pixels.shape
        negate = bool(int(metadata.get("negate", 0)))
        occupancy = pixels.astype(np.float64) / 255.0 if negate else 1.0 - pixels.astype(np.float64) / 255.0
        self.static_free = occupancy < float(metadata["free_thresh"])
        self.clearance = ndimage.distance_transform_edt(self.static_free) * self.resolution

        nav2 = yaml.safe_load(self.nav2_path.read_text(encoding="utf-8"))
        parameters = nav2["global_costmap"]["global_costmap"]["ros__parameters"]
        self.inflation_radius = float(parameters["inflation_layer"]["inflation_radius"])
        footprint = parameters["footprint"]
        if isinstance(footprint, str):
            footprint = yaml.safe_load(footprint)
        self.footprint_radius = max(math.hypot(float(x), float(y)) for x, y in footprint)
        self.path_clearance = self.footprint_radius
        self.endpoint_free = (self.clearance > self.inflation_radius + 1e-9) & (
            self.clearance >= self.path_clearance - 1e-9
        )
        self.path_free = self.clearance >= self.path_clearance - 1e-9
        self.labels, self.component_count = ndimage.label(self.path_free, structure=FOUR_CONNECTED)
        self.x_centers = self.origin_x + (np.arange(self.width) + 0.5) * self.resolution
        self.y_centers = self.origin_y + (np.arange(self.height - 1, -1, -1) + 0.5) * self.resolution

    def candidates(self, region):
        x_min, x_max, y_min, y_max = (float(value) for value in region["xyxy"])
        inside = (
            (self.x_centers[np.newaxis, :] >= x_min)
            & (self.x_centers[np.newaxis, :] <= x_max)
            & (self.y_centers[:, np.newaxis] >= y_min)
            & (self.y_centers[:, np.newaxis] <= y_max)
        )
        rows, cols = np.nonzero(inside & self.endpoint_free)
        return [
            (int(row), int(col), int(self.labels[row, col]))
            for row, col in zip(rows, cols)
        ]

    def pose(self, cell):
        row, col, _ = cell
        return [float(self.x_centers[col]), float(self.y_centers[row])]

    def cell_clearance(self, cell):
        row, col, _ = cell
        return float(self.clearance[row, col])


def choose_pair(rng, spawns, goals_by_component, min_distance, used_pairs):
    if not spawns or not goals_by_component:
        return None, "empty_candidate_region"
    for _ in range(1000):
        spawn = rng.choice(spawns)
        goals = goals_by_component.get(spawn[2])
        if not goals:
            continue
        goal = rng.choice(goals)
        spawn_xy = (spawn[1], spawn[0])
        goal_xy = (goal[1], goal[0])
        if (spawn_xy, goal_xy) in used_pairs:
            continue
        dx = spawn[1] - goal[1]
        dy = spawn[0] - goal[0]
        if math.hypot(dx, dy) < min_distance:
            continue
        used_pairs.add((spawn_xy, goal_xy))
        return (spawn, goal), None
    return None, "sampling_attempts_exhausted"


def main():
    parser = argparse.ArgumentParser(
        description="Generate deterministic, statically reachable Nav2 acceptance scenarios."
    )
    parser.add_argument("--config", default=str(ROOT / "tools/nav_acceptance/random_sampling.yaml"))
    parser.add_argument("--output", required=True)
    parser.add_argument("--seed", type=int)
    parser.add_argument("--count", type=int, help="Override the sample count of every group")
    parser.add_argument("--force", action="store_true")
    args = parser.parse_args()

    config_path = resolve(args.config)
    output_path = resolve(args.output)
    manifest_path = output_path.with_suffix(".manifest.json")
    for path in (output_path, manifest_path):
        if path.exists() and not args.force:
            raise SystemExit(f"refusing to overwrite {path}; use --force")
    output_path.parent.mkdir(parents=True, exist_ok=True)

    config = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    base_spec = yaml.safe_load(resolve(config["base_spec"]).read_text(encoding="utf-8"))
    sampling_map = StaticSamplingMap(config["map"], config["nav2_params"])
    seed = int(config["seed"] if args.seed is None else args.seed)
    rng = random.Random(seed)
    min_pair_cells = float(config.get("min_pair_distance", 0.0)) / sampling_map.resolution
    scenarios = []
    records = []
    group_summaries = []
    used_pairs = set()

    for group in config["groups"]:
        count = int(group["count"] if args.count is None else args.count)
        if count < 1:
            raise ValueError("sample count must be positive")
        spawns = sampling_map.candidates(config["regions"][group["spawn_region"]])
        goals = sampling_map.candidates(config["regions"][group["goal_region"]])
        goals_by_component = defaultdict(list)
        for goal in goals:
            goals_by_component[goal[2]].append(goal)
        generated = 0
        for index in range(count):
            pair, reason = choose_pair(rng, spawns, goals_by_component, min_pair_cells, used_pairs)
            if pair is None:
                raise RuntimeError(f"{group['name']}: {reason} after {generated} samples")
            spawn, goal = pair
            spawn_xy = sampling_map.pose(spawn)
            goal_xy = sampling_map.pose(goal)
            spawn_yaw = rng.uniform(-math.pi, math.pi)
            name = f"{group['name']}_{index + 1:04d}"
            scenario = {
                "name": name,
                "intended_hole": group["intended_hole"],
                "sample_group": group["name"],
                "world": config["world"],
                "spawn": [*spawn_xy, float(config["spawn_z"]), spawn_yaw],
                "observe_sec": float(config["observe_sec"]),
                "goal_timeout_sec": float(config["goal_timeout_sec"]),
                "goal": {"label": "GOAL", "xy": goal_xy, "yaw": 0.0},
                "probes": {"GOAL": goal_xy},
            }
            for key in ("use_icp", "gicp_continuous", "vertical_dynamic_acceleration_limit"):
                if key in config:
                    scenario[key] = config[key]
            scenarios.append(scenario)
            records.append({
                "name": name,
                "intended_hole": group["intended_hole"],
                "group": group["name"],
                "spawn_xy": spawn_xy,
                "goal_xy": goal_xy,
                "spawn_yaw": spawn_yaw,
                "spawn_clearance": sampling_map.cell_clearance(spawn),
                "goal_clearance": sampling_map.cell_clearance(goal),
                "component": spawn[2],
            })
            generated += 1
        group_summaries.append({
            "name": group["name"],
            "generated": generated,
            "spawn_candidates": len(spawns),
            "goal_candidates": len(goals),
            "shared_goal_components": sorted(goals_by_component),
        })

    document = {
        "question": base_spec.get("question", "Randomized navigation acceptance"),
        "thresholds": base_spec["thresholds"],
        "sampling": {
            "seed": seed,
            "static_connectivity": "four_connected",
            "endpoint_clearance_strictly_greater_than": sampling_map.inflation_radius,
            "path_clearance_at_least": sampling_map.path_clearance,
        },
        "scenarios": scenarios,
    }
    for key in ("hole_crossing", "hole_gates"):
        if key in base_spec:
            document[key] = base_spec[key]
    output_path.write_text(yaml.safe_dump(document, sort_keys=False, allow_unicode=True), encoding="utf-8")
    manifest = {
        "seed": seed,
        "config": str(config_path),
        "map": {
            "yaml": str(sampling_map.map_path),
            "image": str(sampling_map.image_path),
            "sha256": sha256(sampling_map.image_path),
            "resolution": sampling_map.resolution,
            "origin": sampling_map.metadata["origin"],
        },
        "nav2_params": {
            "path": str(sampling_map.nav2_path),
            "sha256": sha256(sampling_map.nav2_path),
            "inflation_radius": sampling_map.inflation_radius,
            "footprint_circumradius": sampling_map.footprint_radius,
        },
        "connectivity": {
            "rule": "four_connected",
            "path_clearance": sampling_map.path_clearance,
            "component_count": sampling_map.component_count,
        },
        "groups": group_summaries,
        "samples": records,
    }
    manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"generated={len(scenarios)} seed={seed} output={output_path}")
    print(f"manifest={manifest_path}")
    for group in group_summaries:
        print(
            f"{group['name']}: generated={group['generated']} "
            f"spawn_candidates={group['spawn_candidates']} goal_candidates={group['goal_candidates']}"
        )


if __name__ == "__main__":
    main()
