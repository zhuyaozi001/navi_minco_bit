#!/usr/bin/env python3

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import signal
import subprocess
import time
from datetime import datetime
from pathlib import Path

import yaml

from batch_results import (
    atomic_json, build_run_result, load_run_results, write_batch_outputs,
)

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_RUNNER = ROOT / "tools/nav_acceptance/run_cave_experiment.sh"


def now_iso():
    return datetime.now().astimezone().isoformat()


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def git_metadata():
    def run(*args):
        return subprocess.run(
            args, cwd=ROOT, check=True, text=True, stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL).stdout.strip()
    try:
        status = run("git", "status", "--porcelain")
        return {
            "head": run("git", "rev-parse", "HEAD"),
            "worktree_dirty": bool(status),
            "worktree_status_sha256": hashlib.sha256(status.encode()).hexdigest(),
        }
    except (OSError, subprocess.CalledProcessError):
        return {"head": None, "worktree_dirty": None, "worktree_status_sha256": None}


class ResourceExhausted(RuntimeError):
    pass


def check_resources(root, min_disk_mb, min_memory_mb):
    free_mb = shutil.disk_usage(root).free / (1024 * 1024)
    if free_mb < min_disk_mb:
        raise ResourceExhausted(f"disk free {free_mb:.1f} MiB < {min_disk_mb} MiB")
    available_mb = None
    try:
        for line in Path("/proc/meminfo").read_text().splitlines():
            if line.startswith("MemAvailable:"):
                available_mb = float(line.split()[1]) / 1024
                break
    except OSError:
        pass
    if available_mb is not None and available_mb < min_memory_mb:
        raise ResourceExhausted(f"memory available {available_mb:.1f} MiB < {min_memory_mb} MiB")
    return {"disk_free_mb": free_mb, "memory_available_mb": available_mb}


def terminate_process_group(process):
    if process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait(timeout=10)
    except ProcessLookupError:
        pass


def load_spec(path):
    spec = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    names = [scenario["name"] for scenario in spec["scenarios"]]
    if len(names) != len(set(names)):
        raise ValueError("scenario names must be unique")
    for scenario in spec["scenarios"]:
        if scenario.get("intended_hole") not in ("A", "B", "C"):
            raise ValueError(f"{scenario['name']}: intended_hole must be A, B or C")
    return spec


def initialize_batch(root, spec_path, runner_path, args):
    manifest_path = root / "batch_manifest.json"
    state_path = root / "batch_state.json"
    spec_hash = sha256(spec_path)
    if manifest_path.exists() and not args.resume:
        raise RuntimeError(f"batch exists: {root}; use --resume")
    if root.exists() and any(root.iterdir()) and not manifest_path.exists():
        raise RuntimeError(f"refusing to use nonempty directory without batch_manifest.json: {root}")
    root.mkdir(parents=True, exist_ok=True)
    if manifest_path.exists():
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        if manifest["spec_sha256"] != spec_hash:
            raise RuntimeError("specification changed; use a new batch directory")
        if manifest["domain"] != args.domain:
            raise RuntimeError("ROS domain changed; use the original domain")
        if manifest["runner_sha256"] != sha256(runner_path):
            raise RuntimeError("runner changed; use a new batch directory")
    else:
        manifest = {
            "created_at": now_iso(),
            "spec": str(spec_path),
            "spec_sha256": spec_hash,
            "runner": str(runner_path),
            "runner_sha256": sha256(runner_path),
            "controller_sha256": sha256(Path(__file__).resolve()),
            "domain": args.domain,
            "workspace": args.ws,
            "scenario_timeout_sec": args.scenario_timeout_sec,
            "git": git_metadata(),
        }
        atomic_json(manifest_path, manifest)
    if state_path.exists():
        state = json.loads(state_path.read_text(encoding="utf-8"))
    else:
        state = {
            "spec_sha256": spec_hash,
            "batch_status": "PENDING",
            "scenarios": {},
            "updated_at": now_iso(),
        }
    return manifest, state


def scenario_state(state, scenario):
    return state["scenarios"].setdefault(scenario["name"], {
        "status": "PENDING", "batch_attempt": 0, "verdict": None,
    })


def save_state(root, state):
    state["updated_at"] = now_iso()
    atomic_json(root / "batch_state.json", state)


def run_scenario(args, spec, scenario, attempt, attempt_root, log_path):
    command = [
        "bash", str(args.runner_script), "--spec", str(args.spec),
        "--scenario", scenario["name"], "--out-root", str(attempt_root),
        "--domain", str(args.domain),
    ]
    environment = os.environ.copy()
    environment["WS"] = args.ws
    started = time.monotonic()
    runner_status = "COMPLETE"
    runner_error = None
    with Path(log_path).open("w", encoding="utf-8") as log:
        process = subprocess.Popen(
            command, cwd=ROOT, env=environment, stdout=log,
            stderr=subprocess.STDOUT, start_new_session=True)
        try:
            while process.poll() is None:
                elapsed = time.monotonic() - started
                if elapsed > args.scenario_timeout_sec:
                    runner_status = "TIMEOUT"
                    runner_error = f"outer watchdog after {elapsed:.1f}s"
                    terminate_process_group(process)
                    break
                try:
                    check_resources(args.out_root, args.min_disk_mb, args.min_memory_mb)
                except ResourceExhausted as error:
                    runner_status = "RESOURCE_EXHAUSTED"
                    runner_error = str(error)
                    terminate_process_group(process)
                    break
                time.sleep(0.5)
        except BaseException:
            terminate_process_group(process)
            raise
    return runner_status, process.returncode, runner_error, time.monotonic() - started


def main():
    parser = argparse.ArgumentParser(description="Serial, resumable Gazebo navigation batch runner")
    parser.add_argument("--spec", required=True)
    parser.add_argument("--out-root", required=True)
    parser.add_argument("--scenario", action="append", default=[])
    parser.add_argument("--max-runs", type=int)
    parser.add_argument("--resume", action="store_true")
    parser.add_argument("--domain", type=int, default=71)
    parser.add_argument("--ws", default=os.environ.get("WS", "/home/gwood/bit_ws_mnt"))
    parser.add_argument("--scenario-timeout-sec", type=float, default=600.0)
    parser.add_argument("--min-disk-mb", type=float, default=1024.0)
    parser.add_argument("--min-memory-mb", type=float, default=512.0)
    parser.add_argument("--max-consecutive-infra", type=int, default=3)
    parser.add_argument("--runner-script", default=str(DEFAULT_RUNNER), help=argparse.SUPPRESS)
    args = parser.parse_args()
    args.spec = str(Path(args.spec).resolve())
    args.out_root = Path(args.out_root).resolve()
    args.runner_script = str(Path(args.runner_script).resolve())
    if args.max_runs is not None and args.max_runs < 1:
        raise SystemExit("--max-runs must be positive")
    if not Path(args.runner_script).is_file():
        raise SystemExit(f"runner not found: {args.runner_script}")
    spec = load_spec(args.spec)
    selected = spec["scenarios"]
    if args.scenario:
        requested = set(args.scenario)
        selected = [scenario for scenario in selected if scenario["name"] in requested]
        missing = requested - {scenario["name"] for scenario in selected}
        if missing:
            raise SystemExit(f"unknown scenarios: {sorted(missing)}")
    manifest, state = initialize_batch(args.out_root, args.spec, args.runner_script, args)
    state["batch_status"] = "RUNNING"
    for scenario in selected:
        current = scenario_state(state, scenario)
        if current["status"] == "RUNNING":
            current["status"] = "PENDING"
            current["interrupted_at"] = now_iso()
    save_state(args.out_root, state)
    write_batch_outputs(args.out_root, load_run_results(args.out_root))

    completed = 0
    consecutive_infra = 0
    interrupted = False
    try:
        for scenario in selected:
            if args.max_runs is not None and completed >= args.max_runs:
                break
            current = scenario_state(state, scenario)
            result_path = args.out_root / "scenarios" / scenario["name"] / "run_result.json"
            if args.resume and current.get("verdict") in ("VALID_PASS", "VALID_FAIL", "INFRA_INVALID") and result_path.is_file():
                print(f"RUN_SKIP {scenario['name']} verdict={current['verdict']}", flush=True)
                continue
            resources = check_resources(args.out_root, args.min_disk_mb, args.min_memory_mb)
            attempt = int(current.get("batch_attempt", 0)) + 1
            current.update({"status": "STARTING", "batch_attempt": attempt, "resources": resources})
            save_state(args.out_root, state)
            scenario_dir = args.out_root / "scenarios" / scenario["name"]
            attempt_root = scenario_dir / f"attempt_{attempt}"
            attempt_root.mkdir(parents=True, exist_ok=True)
            log_path = scenario_dir / f"runner_attempt_{attempt}.log"
            started_at = now_iso()
            current["status"] = "COLLECTING"
            save_state(args.out_root, state)
            print(f"RUN_START {scenario['name']} attempt={attempt} domain={args.domain}", flush=True)
            runner_status, returncode, runner_error, elapsed = run_scenario(
                args, spec, scenario, attempt, attempt_root, log_path)
            result_dir = attempt_root / scenario["name"]
            result = build_run_result(
                spec, scenario, result_dir, runner_status, returncode,
                attempt, started_at, elapsed, runner_error)
            if returncode != 0:
                result.update({
                    "status": "INFRA_INVALID", "verdict": "INFRA_INVALID",
                    "infra_reason": f"RUNNER_RETURNCODE_{returncode}",
                    "task_geometric_pass": False,
                })
                result["failure_labels"], result["primary_failure"] = (
                    ["INFRA_INVALID"], result["infra_reason"])
            atomic_json(result_path, result)
            current.update({
                "status": result["verdict"], "verdict": result["verdict"],
                "primary_failure": result["primary_failure"], "finished_at": now_iso(),
            })
            save_state(args.out_root, state)
            write_batch_outputs(args.out_root, load_run_results(args.out_root))
            completed += 1
            consecutive_infra = consecutive_infra + 1 if result["status"] == "INFRA_INVALID" else 0
            print(
                f"RUN_COMPLETE {scenario['name']} verdict={result['verdict']} "
                f"primary={result['primary_failure']} elapsed={elapsed:.1f}s", flush=True)
            if consecutive_infra >= args.max_consecutive_infra:
                state["batch_status"] = "PAUSED_CONSECUTIVE_INFRA"
                save_state(args.out_root, state)
                break
    except KeyboardInterrupt:
        interrupted = True
        state["batch_status"] = "INTERRUPTED"
        save_state(args.out_root, state)
    except ResourceExhausted as error:
        state["batch_status"] = "PAUSED_RESOURCE"
        state["resource_error"] = str(error)
        save_state(args.out_root, state)
        print(f"BATCH_PAUSE {error}", flush=True)
    if not interrupted and state["batch_status"] == "RUNNING":
        pending = [
            scenario["name"] for scenario in spec["scenarios"]
            if scenario_state(state, scenario).get("verdict") not in ("VALID_PASS", "VALID_FAIL", "INFRA_INVALID")
        ]
        state["batch_status"] = "COMPLETE" if not pending else "PARTIAL"
        save_state(args.out_root, state)
    summary = write_batch_outputs(args.out_root, load_run_results(args.out_root))
    print(json.dumps({
        "batch_status": state["batch_status"], "executed_this_invocation": completed,
        "total_results": summary["total_runs"], "out_root": str(args.out_root),
    }, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
