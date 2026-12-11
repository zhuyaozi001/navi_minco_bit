#!/usr/bin/env python3

from __future__ import annotations

import csv
import json
import math
import statistics
from collections import Counter
from pathlib import Path


def atomic_json(path, document):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(document, ensure_ascii=False, indent=2, allow_nan=True) + "\n", encoding="utf-8")
    temporary.replace(path)


def finite(value):
    try:
        return value is not None and math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def numeric_stats(values):
    values = [float(value) for value in values if finite(value)]
    if not values:
        return None
    return {
        "count": len(values),
        "min": min(values),
        "mean": statistics.fmean(values),
        "median": statistics.median(values),
        "max": max(values),
    }


def read_samples(result_dir, goal_xy):
    samples = []
    path = Path(result_dir) / "samples.csv"
    if path.is_file():
        with path.open(newline="", encoding="utf-8") as handle:
            for row in csv.DictReader(handle):
                if not all(finite(row.get(key)) for key in ("stamp", "gt_x", "gt_y")):
                    continue
                samples.append(row)
    unique = {}
    for row in samples:
        unique[float(row["stamp"])] = row
    ordered = [unique[stamp] for stamp in sorted(unique)]
    distances = []
    for row in ordered:
        row["goal_distance"] = math.hypot(float(row["gt_x"]) - goal_xy[0], float(row["gt_y"]) - goal_xy[1])
        distances.append(row["goal_distance"])
    if not ordered:
        trajectory_path = Path(result_dir) / "gt_trajectory.csv"
        if trajectory_path.is_file():
            with trajectory_path.open(newline="", encoding="utf-8") as handle:
                for row in csv.DictReader(handle):
                    if not all(finite(row.get(key)) for key in ("stamp", "x", "y")):
                        continue
                    distance = math.hypot(float(row["x"]) - goal_xy[0], float(row["y"]) - goal_xy[1])
                    distances.append(distance)
                    ordered.append({
                        "stamp": row["stamp"], "gt_x": row["x"], "gt_y": row["y"],
                        "gt_speed": None, "anchor_error": None, "goal_distance": distance,
                    })
    return ordered, distances


def hole_metrics(summary, intended_hole):
    holes = summary.get("hole_crossing", {}).get("holes", {})
    entered = {}
    crossed = {}
    for hole, data in holes.items():
        entered[hole] = int(data["forward"]["entries"] + data["reverse"]["entries"])
        crossed[hole] = int(data["crossing_count"])
    other_entered = sorted(hole for hole, count in entered.items() if hole != intended_hole and count > 0)
    other_crossed = sorted(hole for hole, count in crossed.items() if hole != intended_hole and count > 0)
    intended_entered = entered.get(intended_hole, 0) > 0
    intended_crossed = crossed.get(intended_hole, 0) > 0
    if intended_crossed:
        route_selection = "INTENDED_CROSSED"
    elif intended_entered:
        route_selection = "INTENDED_ENTERED_NOT_CROSSED"
    elif other_crossed:
        route_selection = "OTHER_HOLE_CROSSED"
    elif other_entered:
        route_selection = "OTHER_HOLE_ENTERED"
    else:
        route_selection = "NO_HOLE_ENTRY"
    return {
        "intended_entered": intended_entered,
        "intended_crossed": intended_crossed,
        "entered": entered,
        "crossed": crossed,
        "other_entered": other_entered,
        "other_crossed": other_crossed,
        "route_selection": route_selection,
    }


def failure_classification(result):
    if result["status"] == "INFRA_INVALID":
        return ["INFRA_INVALID"], result.get("infra_reason", "INFRA_INVALID")
    labels = []
    holes = result["holes"]
    logs = result["log_counts"]
    if not holes["intended_entered"]:
        labels.append("INTENDED_HOLE_NOT_ENTERED")
    if holes["intended_entered"] and not holes["intended_crossed"]:
        labels.append("INTENDED_HOLE_NOT_CROSSED")
    if holes["route_selection"].startswith("OTHER_HOLE"):
        labels.append("ROUTE_SELECTION_OTHER_HOLE")
    if logs.get("smac_open_exhausted", 0):
        labels.append("SMAC_OPEN_EXHAUSTED")
    if logs.get("trajectory_validation_failed", 0):
        labels.append("TRAJECTORY_VALIDATION_FAILED")
    if not result["gt_reached_goal"]:
        labels.append("GOAL_NOT_REACHED")
    if result["action_status"] != "SUCCEEDED":
        labels.append("ACTION_" + str(result["action_status"]))
    if result["stopped"] is False:
        labels.append("STOP_NOT_CONFIRMED")
    if not labels:
        return [], "NONE"
    if not holes["intended_entered"]:
        primary = "SMAC_OPEN_EXHAUSTED" if logs.get("smac_open_exhausted", 0) else "INTENDED_HOLE_NOT_ENTERED"
    elif not holes["intended_crossed"]:
        primary = "TRAJECTORY_VALIDATION_FAILED" if logs.get("trajectory_validation_failed", 0) else "INTENDED_HOLE_NOT_CROSSED"
    elif not result["gt_reached_goal"]:
        primary = "GOAL_NOT_REACHED"
    elif result["action_status"] != "SUCCEEDED":
        primary = "ACTION_" + str(result["action_status"])
    elif result["stopped"] is False:
        primary = "STOP_NOT_CONFIRMED"
    else:
        primary = labels[0]
    return labels, primary


def build_run_result(spec, scenario, result_dir, runner_status, runner_returncode,
                     batch_attempt, started_at, elapsed_sec, runner_error=None):
    result_dir = Path(result_dir)
    summary_path = result_dir / "summary.json"
    summary = None
    if summary_path.is_file():
        summary = json.loads(summary_path.read_text(encoding="utf-8"))
    intended_hole = scenario["intended_hole"]
    result = {
        "scenario": scenario["name"],
        "sample_group": scenario.get("sample_group", scenario["name"]),
        "intended_hole": intended_hole,
        "spawn": scenario["spawn"],
        "goal": scenario["goal"],
        "batch_attempt": batch_attempt,
        "runner_status": runner_status,
        "runner_returncode": runner_returncode,
        "runner_error": runner_error,
        "started_at": started_at,
        "elapsed_sec": elapsed_sec,
        "result_dir": str(result_dir),
        "status": "INFRA_INVALID",
        "verdict": "INFRA_INVALID",
        "infra_reason": None,
        "collision_status": "NOT_EVALUATED",
        "clean_pass": None,
        "strict_task_pass": None,
    }
    if summary is None:
        result["infra_reason"] = "SUMMARY_MISSING"
        result["failure_labels"], result["primary_failure"] = failure_classification(result)
        return result

    thresholds = spec.get("thresholds", {})
    goal_tolerance = float(thresholds.get("goal_tolerance", 0.35))
    stop_speed_max = float(thresholds.get("stop_speed_max", 0.10))
    ordered, distances = read_samples(result_dir, scenario["goal"]["xy"])
    final_distance = distances[-1] if distances else None
    closest_distance = min(distances) if distances else None
    final_speed = None
    max_anchor_error = None
    if ordered:
        speed = ordered[-1].get("gt_speed")
        final_speed = float(speed) if finite(speed) else None
        anchor_values = [abs(float(row["anchor_error"])) for row in ordered if finite(row.get("anchor_error"))]
        max_anchor_error = max(anchor_values) if anchor_values else None
    holes = hole_metrics(summary, intended_hole)
    action_status = summary.get("action_status", "MISSING")
    gt_reached = final_distance is not None and final_distance <= goal_tolerance
    stopped = final_speed <= stop_speed_max if final_speed is not None else None
    result.update({
        "action_status": action_status,
        "gt_final_distance": final_distance,
        "gt_closest_distance": closest_distance,
        "gt_final_speed": final_speed,
        "gt_reached_goal": gt_reached,
        "stopped": stopped,
        "goal_tolerance": goal_tolerance,
        "stop_speed_max": stop_speed_max,
        "max_anchor_error": max_anchor_error,
        "localization_valid": bool(summary.get("localization_valid")),
        "localization_invalid_reasons": summary.get("localization_invalid_reasons", {}),
        "gt_trajectory_samples": int(summary.get("gt_trajectory_samples", 0)),
        "gt_z": summary.get("gt_z"),
        "holes": holes,
        "log_counts": summary.get("log_counts", {}),
        "hole_crossing_status": summary.get("hole_crossing", {}).get("status", "MISSING"),
    })
    max_abs_z = float(spec.get("hole_crossing", {}).get("max_abs_z", 2.0))
    gt_z = result["gt_z"] or {}
    gt_z_healthy = all(
        not finite(gt_z.get(key)) or abs(float(gt_z[key])) <= max_abs_z
        for key in ("min", "max")
    )
    missing = []
    if result["gt_trajectory_samples"] < 2:
        missing.append("GT_TRAJECTORY_MISSING")
    if result["hole_crossing_status"] != "EVALUATED":
        missing.append("HOLE_CROSSING_NOT_EVALUATED")
    if not result["localization_valid"]:
        missing.append("LOCALIZATION_DATA_INVALID")
    if not gt_z_healthy:
        missing.append("GT_Z_UNHEALTHY")
    if not distances:
        missing.append("GOAL_DISTANCE_MISSING")
    if missing:
        result["infra_reason"] = "+".join(missing)
    else:
        result["status"] = "VALID"
        geometric_pass = action_status == "SUCCEEDED" and gt_reached and holes["intended_crossed"]
        result["verdict"] = "VALID_PASS" if geometric_pass else "VALID_FAIL"
        result["task_geometric_pass"] = geometric_pass
    result["failure_labels"], result["primary_failure"] = failure_classification(result)
    if result["verdict"] == "VALID_PASS":
        result["failure_labels"] = []
        result["primary_failure"] = "NONE"
    return result


def wilson_interval(successes, total, z=1.959963984540054):
    if total == 0:
        return None
    proportion = successes / total
    denominator = 1.0 + z * z / total
    center = (proportion + z * z / (2 * total)) / denominator
    margin = z * math.sqrt(proportion * (1 - proportion) / total + z * z / (4 * total * total)) / denominator
    return [max(0.0, center - margin), min(1.0, center + margin)]


def group_statistics(results, key):
    grouped = {}
    for result in results:
        grouped.setdefault(result[key], []).append(result)
    output = {}
    for name, group in sorted(grouped.items()):
        valid = [result for result in group if result["status"] == "VALID"]
        infra = [result for result in group if result["status"] == "INFRA_INVALID"]
        task_pass = sum(result["verdict"] == "VALID_PASS" for result in valid)
        entered = sum(result["holes"]["intended_entered"] for result in valid)
        crossed = sum(result["holes"]["intended_crossed"] for result in valid)
        output[name] = {
            "total_runs": len(group),
            "valid_runs": len(valid),
            "infra_invalid_runs": len(infra),
            "task_pass_runs": task_pass,
            "task_pass_rate": task_pass / len(valid) if valid else None,
            "task_pass_wilson95": wilson_interval(task_pass, len(valid)),
            "goal_reached_runs": sum(bool(result.get("gt_reached_goal")) for result in valid),
            "hole_entered_runs": entered,
            "hole_crossed_runs": crossed,
            "conditional_cross_rate": crossed / entered if entered else None,
            "conditional_cross_wilson95": wilson_interval(crossed, entered),
            "route_other_hole_runs": sum(result["holes"]["route_selection"].startswith("OTHER_HOLE") for result in valid),
            "stopped_runs": sum(result.get("stopped") is True for result in valid),
            "collision_status": "NOT_EVALUATED",
            "clean_pass_runs": None,
            "elapsed_sec": numeric_stats(result["elapsed_sec"] for result in group),
            "gt_final_distance": numeric_stats(result.get("gt_final_distance") for result in valid),
            "max_anchor_error": numeric_stats(result.get("max_anchor_error") for result in valid),
            "primary_failures": dict(Counter(
                result["primary_failure"] for result in valid if result["verdict"] != "VALID_PASS")),
        }
    return output


def load_run_results(root):
    results = []
    for path in sorted(Path(root).glob("scenarios/*/run_result.json")):
        results.append(json.loads(path.read_text(encoding="utf-8")))
    return results


def percent(value):
    return "—" if value is None else f"{100 * value:.1f}%"


def interval_text(interval):
    return "—" if interval is None else f"[{100 * interval[0]:.1f}%, {100 * interval[1]:.1f}%]"


def write_batch_outputs(root, results):
    root = Path(root)
    root.mkdir(parents=True, exist_ok=True)
    summary = {
        "total_runs": len(results),
        "valid_runs": sum(result["status"] == "VALID" for result in results),
        "infra_invalid_runs": sum(result["status"] == "INFRA_INVALID" for result in results),
        "valid_pass_runs": sum(result["verdict"] == "VALID_PASS" for result in results),
        "collision_status": "NOT_EVALUATED",
        "clean_pass_runs": None,
        "by_intended_hole": group_statistics(results, "intended_hole"),
        "by_sample_group": group_statistics(results, "sample_group"),
    }
    atomic_json(root / "summary.json", summary)
    fields = [
        "scenario", "sample_group", "intended_hole", "status", "verdict", "primary_failure",
        "action_status", "gt_final_distance", "gt_closest_distance", "gt_final_speed",
        "gt_reached_goal", "stopped", "max_anchor_error", "elapsed_sec", "batch_attempt",
        "runner_returncode", "infra_reason", "result_dir",
    ]
    with (root / "runs.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for result in results:
            writer.writerow({key: result.get(key) for key in fields})
    lines = [
        "# 批量导航实验报告", "",
        f"- 总轮次：{summary['total_runs']}",
        f"- 有效导航结果：{summary['valid_runs']}",
        f"- 环境无效：{summary['infra_invalid_runs']}",
        f"- 几何任务通过：{summary['valid_pass_runs']}",
        "- 物理碰撞：NOT_EVALUATED；不输出 clean-pass 数量。", "",
        "几何任务通过 = action SUCCEEDED + GZ 最终到点 + 目标洞完整穿越；严格任务通过还需物理碰撞与停稳判据。", "",
        "| 目标洞 | 有效任务 | 几何任务通过 | 任务通过率 [95% CI] | 入口到达 | 完整穿越 | 入口后通过率 | 选其他洞 | 环境无效 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for hole, data in summary["by_intended_hole"].items():
        lines.append(
            f"| {hole} | {data['valid_runs']} | {data['task_pass_runs']} | "
            f"{percent(data['task_pass_rate'])} {interval_text(data['task_pass_wilson95'])} | "
            f"{data['hole_entered_runs']} | {data['hole_crossed_runs']} | "
            f"{percent(data['conditional_cross_rate'])} | {data['route_other_hole_runs']} | "
            f"{data['infra_invalid_runs']} |")
    lines.extend(["", "## 主要失败原因", "", "| 目标洞 | 原因 | 次数 |", "|---|---|---:|"])
    for hole, data in summary["by_intended_hole"].items():
        for reason, count in sorted(data["primary_failures"].items(), key=lambda item: (-item[1], item[0])):
            lines.append(f"| {hole} | {reason} | {count} |")
    (root / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return summary
