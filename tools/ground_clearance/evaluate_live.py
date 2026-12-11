"""Compare candidate with captured ROG states in the A-opening ROI."""
import json
from collections import Counter
from pathlib import Path

import numpy as np
from candidate import classify

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "docs/ai_refactor_records/data/20261207_ground_clearance_live_v2"
RES = 0.05


def idx(v):
    return int(round(float(v) / RES - 0.5))


def run(path):
    meta = json.loads((path / "metadata.json").read_text())
    snap = np.load(path / "states.npz")
    occ = {tuple(idx(v) for v in point) for point in snap["occupied"]}
    unknown = {tuple(idx(v) for v in point) for point in snap["unknown"]}
    overlap = len(occ & unknown)
    # Fixed A-hole calibration is a diagnostic reference, not an online solution.
    anchors = [(x, y, (z + 0.5) * RES) for x, y, z in occ if z == -5]
    counts, transitions = Counter(), Counter()
    examples = []
    ox, oy = meta["grid_origin"]
    for x in range(26, 46):
        for y in range(0, 22):
            cx, cy = (x + 0.5) * RES, (y + 0.5) * RES
            gx, gy = int((cx - ox) / meta["resolution"]), int((cy - oy) / meta["resolution"])
            value = int(snap["grid"][gy * meta["grid_width"] + gx])
            original = {0: "unknown", 33: "free", 66: "free", 100: "occupied"}[value]
            local = [((ax-x)*RES, (ay-y)*RES, az) for ax, ay, az in anchors
                     if abs(ax-x) <= 6 and abs(ay-y) <= 6]
            column = [((z + 0.5) * RES,
                       "occupied" if (x,y,z) in occ else "unknown" if (x,y,z) in unknown else "free")
                      for z in range(-10, 10)]
            decision, reason = classify(column, local, original, resolution=RES,
                vehicle_height=0.2137, margin=0.0263, anchor_radius=0.3,
                ground_tolerance=0.04, ground_band=0.05)
            counts[reason] += 1
            transitions[f"{original}->{decision}"] += 1
            if decision != original:
                examples.append({"x": cx, "y": cy, "original": original,
                                 "candidate": decision, "reason": reason})
    return {"snapshot": path.name, "stamps": meta["stamps"], "overlapping_states": overlap,
            "anchor_count": len(anchors), "reasons": dict(counts),
            "transitions": dict(transitions), "changed_cells": examples}


if __name__ == "__main__":
    result = {"limitations": ["A-hole fixed ground-height reference is manually calibrated",
                "free inferred only inside captured ROI from complement of occupied and unknown",
                "matching visualization stamps do not establish atomic snapshot of map update",
                "static scene only; changed cells are not independently labelled as wall or opening"],
              "snapshots": [run(DATA / f"snapshot_{i}") for i in range(3)]}
    (DATA / "comparison.json").write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    for snap in result["snapshots"]:
        print(snap["snapshot"], snap["reasons"], snap["transitions"], "overlap", snap["overlapping_states"])
