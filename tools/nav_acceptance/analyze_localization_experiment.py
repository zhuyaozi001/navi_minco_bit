#!/usr/bin/env python3
"""Summarize controlled localization experiments without using GT as navigation input."""

import argparse
import csv
import json
import math
import statistics
from pathlib import Path

import yaml


def finite(value):
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def path_length(rows, x_key, y_key):
    return sum(
        math.hypot(float(b[x_key]) - float(a[x_key]), float(b[y_key]) - float(a[y_key]))
        for a, b in zip(rows, rows[1:])
    )


def summarize_samples(rows, goal):
    by_stamp = {}
    for row in rows:
        by_stamp[float(row["stamp"])] = row
    track = [by_stamp[stamp] for stamp in sorted(by_stamp)]
    stationary = [row for row in track if row["phase"] in ("wait", "observe")]
    motion = [row for row in track if row["phase"] in ("goal", "final")]
    false_motion = 0
    for a, b in zip(track, track[1:]):
        gt_step = math.hypot(float(b["gt_x"]) - float(a["gt_x"]), float(b["gt_y"]) - float(a["gt_y"]))
        est_step = math.hypot(float(b["est_x"]) - float(a["est_x"]), float(b["est_y"]) - float(a["est_y"]))
        false_motion += int(gt_step < 0.002 and est_step > 0.02)

    gt_motion = path_length(motion, "gt_x", "gt_y")
    est_motion = path_length(motion, "est_x", "est_y")
    result = {
        "samples": len(track),
        "stationary_gt_path": path_length(stationary, "gt_x", "gt_y"),
        "stationary_est_path": path_length(stationary, "est_x", "est_y"),
        "stationary_err_end": float(stationary[-1]["anchor_error"]) if stationary else None,
        "motion_gt_path": gt_motion,
        "motion_est_path": est_motion,
        "motion_est_gt_ratio": est_motion / gt_motion if gt_motion > 0.1 else None,
        "err_end": float(track[-1]["anchor_error"]),
        "err_max": max(float(row["anchor_error"]) for row in track),
        "yaw_err_end": float(track[-1]["yaw_error"]),
        "yaw_err_max_abs": max(abs(float(row["yaw_error"])) for row in track),
        "lio_yaw_err_end": float(track[-1]["lio_yaw_error"]) if "lio_yaw_error" in track[-1] else None,
        "lio_yaw_err_max_abs": max(abs(float(row["lio_yaw_error"])) for row in track)
        if "lio_yaw_error" in track[-1] else None,
        "false_motion_count": false_motion,
        "lidar_points_median": statistics.median(float(row["lidar_points"]) for row in track),
        "lidar_age_max_ms": max(float(row["lidar_age_ms"]) for row in track),
        "imu_raw_vertical_absmax": max(abs(float(row["imu_raw_dyn_z"])) for row in track),
        "imu_filtered_vertical_absmax": max(abs(float(row["imu_filtered_dyn_z"])) for row in track),
    }
    if goal:
        gx, gy = goal["xy"]
        result["gt_goal_min"] = min(
            math.hypot(float(row["gt_x"]) - gx, float(row["gt_y"]) - gy) for row in track
        )
        result["gt_goal_final"] = math.hypot(float(track[-1]["gt_x"]) - gx, float(track[-1]["gt_y"]) - gy)
        result["est_goal_final"] = math.hypot(
            float(track[-1]["est_x"]) - gx, float(track[-1]["est_y"]) - gy
        )
    invalid = [row for row in track if row.get("localization_valid", "1") != "1"]
    reasons = {}
    for row in invalid:
        reason = row.get("localization_invalid_reason", "UNKNOWN")
        reasons[reason] = reasons.get(reason, 0) + 1
    skew_values = [abs(float(row["tf_lio_skew_ms"])) for row in track if finite(row.get("tf_lio_skew_ms"))]
    result.update({
        "localization_valid": not invalid,
        "localization_invalid_samples": len(invalid),
        "localization_invalid_reasons": reasons,
        "max_abs_tf_lio_skew_ms": max(skew_values) if skew_values else None,
    })
    if invalid:
        for key in (
            "stationary_est_path", "stationary_err_end", "motion_est_path", "motion_est_gt_ratio",
            "err_end", "err_max", "yaw_err_end", "yaw_err_max_abs", "lio_yaw_err_end",
            "lio_yaw_err_max_abs", "false_motion_count", "est_goal_final",
        ):
            if key in result:
                result[key] = None
    return result


def summarize_gicp(path):
    files = sorted(path.parent.glob(path.name.replace("attempt1", "attempt*")))
    files = [file for file in files if file.is_file()]
    if not files:
        return {"gicp_rows": 0}
    rows = []
    for file in files:
        with file.open(newline="") as stream:
            rows.extend(csv.DictReader(stream))
    if not rows:
        return {"gicp_rows": 0}
    result = {
        "gicp_rows": len(rows),
        "gicp_quality_accepted": sum(row["quality_accepted"] == "1" for row in rows),
        "gicp_localized": sum(row["localized"] == "1" for row in rows),
        "gicp_last_state": rows[-1]["state"],
        "gicp_last_inlier_ratio": float(rows[-1]["inlier_ratio"]),
        "gicp_last_overlap_ratio": float(rows[-1]["overlap_ratio"]),
    }
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, required=True)
    args = parser.parse_args()
    root = args.root
    spec_path = Path(__file__).with_name("localization_experiment.yaml")
    spec = yaml.safe_load(spec_path.read_text())
    scenarios = {scenario["name"]: scenario for scenario in spec["scenarios"]}

    output = {}
    for directory in sorted(root.iterdir()):
        if not directory.is_dir() or directory.name not in scenarios:
            continue
        sample_path = directory / "samples.csv"
        if not sample_path.is_file():
            continue
        with sample_path.open(newline="") as stream:
            rows = list(csv.DictReader(stream))
        summary_path = directory / "summary.json"
        action = json.loads(summary_path.read_text())["action_status"] if summary_path.is_file() else None
        scenario = scenarios[directory.name]
        result = {
            "action": action,
            "world": scenario["world"],
            "use_icp": bool(scenario.get("use_icp", False)),
            "gicp_continuous": bool(scenario.get("gicp_continuous", False)),
        }
        result.update(summarize_samples(rows, scenario.get("goal")))
        result.update(summarize_gicp(directory / "gicp_results_attempt1.csv"))
        output[directory.name] = result

    (root / "analysis.json").write_text(json.dumps(output, indent=2) + "\n")
    fieldnames = sorted({key for result in output.values() for key in result})
    with (root / "analysis.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=["scenario"] + fieldnames)
        writer.writeheader()
        for name, result in output.items():
            writer.writerow({"scenario": name, **result})

    for name, result in output.items():
        if not result["localization_valid"]:
            print(
                name,
                f"action={result['action']}",
                "localization=INVALID",
                f"invalid_samples={result['localization_invalid_samples']}",
                f"reasons={result['localization_invalid_reasons']}",
                f"gt_goal={result.get('gt_goal_final')}",
            )
            continue
        print(
            name,
            f"action={result['action']}",
            "localization=VALID",
            f"err_end={result['err_end']:.3f}",
            f"err_max={result['err_max']:.3f}",
            f"motion_ratio={result['motion_est_gt_ratio']}",
            f"gt_goal={result.get('gt_goal_final')}",
            f"gicp={result.get('gicp_rows', 0)}/{result.get('gicp_localized', 0)}",
        )


if __name__ == "__main__":
    main()
