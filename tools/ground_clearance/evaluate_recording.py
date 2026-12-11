"""Evaluate against archived occupied-only snapshots; missing voxels stay unknown."""
import csv
import json
import math
from collections import Counter, defaultdict
from pathlib import Path

from candidate import classify

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "docs/ai_refactor_records/data/20261201_full_rog_columns"
OUTPUT = ROOT / "docs/ai_refactor_records/data/20261207_ground_clearance_offline"
RES = 0.05


def voxel_index(value):
    # Published ROG coordinates are voxel centres at half-integer multiples.
    return round(value / RES - 0.5)


def evaluate(snapshot):
    directory = SOURCE / snapshot
    grids = json.loads((directory / "grids.json").read_text())
    meta = json.loads((directory / "metadata.json").read_text())
    grid = grids["type"]
    columns = defaultdict(list)
    with (directory / "raw_occupied.csv").open() as stream:
        for row in csv.DictReader(stream):
            x, y, z = (float(row[k]) for k in ("x", "y", "z"))
            columns[(voxel_index(x), voxel_index(y))].append((z, "occupied"))
    # A fixed, manually selected ground-height window from the earlier A-hole
    # geometric audit is used only for this diagnostic, not an online estimator.
    anchors = [(x, y, z) for (x, y), col in columns.items() for z, _ in col
               if -0.235 <= z <= -0.165]
    reasons, transitions = Counter(), Counter()
    for (x, y), col in columns.items():
        cx, cy = (x + 0.5) * RES, (y + 0.5) * RES
        ix = math.floor((cx - grid["origin"][0]) / grid["resolution"])
        iy = math.floor((cy - grid["origin"][1]) / grid["resolution"])
        if not (0 <= ix < grid["width"] and 0 <= iy < grid["height"]):
            continue
        value = grid["data"][iy * grid["width"] + ix]
        original = {0: "unknown", 33: "free", 66: "free", 100: "occupied"}[value]
        local = [((ax - x) * RES, (ay - y) * RES, az) for ax, ay, az in anchors
                 if abs(ax - x) <= 6 and abs(ay - y) <= 6]
        decision, reason = classify(col, local, original, resolution=RES,
            vehicle_height=0.2137, margin=0.0263, anchor_radius=0.3,
            ground_tolerance=0.04, ground_band=0.05)
        reasons[reason] += 1
        transitions[f"{original}->{decision}"] += 1
    return {"snapshot": snapshot, "columns": sum(reasons.values()),
            "ground_anchor_voxels": len(anchors), "reasons": dict(reasons),
            "transitions": dict(transitions), "topic_stamps": meta["topic_stamps"]}


if __name__ == "__main__":
    OUTPUT.mkdir(parents=True, exist_ok=True)
    result = {"source": str(SOURCE),
              "limitations": ["occupied-only; missing voxels are unknown",
                  "manually selected ground-height band, not an online ground estimator",
                  "3D and 2D source stamps differ; not a synchronized dynamic comparison",
                  "only columns containing occupied voxels were assessed"],
              "snapshots": [evaluate(f"snapshot_{n}") for n in range(3)]}
    (OUTPUT / "result.json").write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps(result, indent=2, ensure_ascii=False))
