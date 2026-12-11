"""Fireline-style fixed polygon and height crop, for isolated offline evaluation.

Inputs and polygon must already be in the same frame. This is deliberately not
connected to localization or to the navigation map.
"""
import csv
import json
from pathlib import Path


def inside_polygon(x, y, vertices):
    inside = False
    for i, (xi, yi) in enumerate(vertices):
        xj, yj = vertices[i - 1]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
    return inside


def remove_point(point, regions):
    x, y, z = point
    return any(region["min_z"] <= z <= region["max_z"] and
               inside_polygon(x, y, region["vertices"]) for region in regions)


def main():
    root = Path(__file__).resolve().parents[2]
    data = root / "docs/ai_refactor_records/data/20261201_full_rog_columns"
    out = root / "docs/ai_refactor_records/data/20261207_fireline_filter_offline"
    out.mkdir(parents=True, exist_ok=True)
    # Diagnostic A-opening polygon from the surveyed gate centre and directions.
    # Heights are in the recorded cloud frame, and are NOT an online calibration.
    cx, cy = 12.9679, 14.1371
    nx, ny, tx, ty = 0.86055, 0.50937, -0.50937, 0.86055
    corners = [[cx + n*nx + t*tx, cy + n*ny + t*ty]
               for n, t in [(-.15, -.4), (.15, -.4), (.15, .4), (-.15, .4)]]
    regions = [{"vertices": corners, "min_z": 0.0, "max_z": 0.25}]
    report = {"method": "Fireline-style polygon/height removal; diagnostic A gate only",
              "frame": "map via recorded fixed offset", "regions": regions,
              "limitations": ["height and polygon are diagnostic, not calibrated for runtime",
                              "point membership is not obstacle classification",
                              "moving obstacles inside region will also be removed",
                              "not fed into ROG map or localization"], "snapshots": []}
    for i in range(3):
        folder = data / f"snapshot_{i}"
        metadata = json.loads((folder / "metadata.json").read_text())
        offset = metadata["map_from_camera_init_offset"]
        kept = removed = 0
        with (folder / "registered.csv").open() as stream, (out / f"removed_{i}.csv").open("w", newline="") as dst:
            writer = csv.writer(dst)
            writer.writerow(("x_map", "y_map", "z_map"))
            for row in csv.DictReader(stream):
                p = tuple(float(row[k]) + offset[j] for j, k in enumerate(("x", "y", "z")))
                if remove_point(p, regions):
                    writer.writerow(p)
                    removed += 1
                else:
                    kept += 1
        report["snapshots"].append({"snapshot": i, "kept": kept, "removed": removed,
                                    "registered_stamp": metadata["topic_stamps"]["registered"]})
    (out / "result.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
