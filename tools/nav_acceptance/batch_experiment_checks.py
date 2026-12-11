#!/usr/bin/env python3

import json
import os
import subprocess
import tempfile
import textwrap
import unittest
from pathlib import Path

import yaml

from batch_results import wilson_interval

ROOT = Path(__file__).resolve().parents[2]
CONTROLLER = ROOT / "tools/nav_acceptance/batch_experiment.py"


class BatchExperimentTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.spec = self.root / "spec.yaml"
        self.batch = self.root / "batch"
        self.calls = self.root / "calls.jsonl"
        self.fake_runner = self.root / "fake_runner.sh"
        self.fake_worker = self.root / "fake_worker.py"
        scenarios = []
        for name, hole in (("pass_A", "A"), ("fail_B", "B"), ("infra_C", "C")):
            scenarios.append({
                "name": name, "intended_hole": hole, "sample_group": name,
                "spawn": [0.0, 0.0, 0.15, 0.0],
                "goal": {"label": "GOAL", "xy": [1.0, 2.0], "yaw": 0.0},
            })
        self.spec.write_text(yaml.safe_dump({
            "thresholds": {"goal_tolerance": 0.35, "stop_speed_max": 0.10},
            "hole_crossing": {"max_abs_z": 2.0},
            "scenarios": scenarios,
        }))
        self.fake_runner.write_text(textwrap.dedent("""\
            #!/usr/bin/env bash
            set -e
            SPEC=""; SCENARIO=""; OUT=""
            while (($#)); do
              case "$1" in
                --spec) SPEC=$2; shift 2 ;;
                --scenario) SCENARIO=$2; shift 2 ;;
                --out-root) OUT=$2; shift 2 ;;
                --domain) shift 2 ;;
              esac
            done
            exec /usr/bin/python3 "$FAKE_WORKER" "$SPEC" "$SCENARIO" "$OUT"
        """))
        self.fake_worker.write_text(textwrap.dedent("""\
            import csv, json, os, sys, time
            from pathlib import Path
            import yaml
            spec_path, name, out_root = sys.argv[1:]
            with open(os.environ["FAKE_CALL_LOG"], "a") as handle:
                handle.write(json.dumps({"scenario": name}) + "\\n")
            if name == "slow_C":
                time.sleep(30)
            if name.startswith("infra"):
                raise SystemExit(1)
            scenario = next(s for s in yaml.safe_load(open(spec_path))["scenarios"] if s["name"] == name)
            intended = scenario["intended_hole"]
            passed = name.startswith("pass")
            out = Path(out_root) / name
            out.mkdir(parents=True, exist_ok=True)
            holes = {}
            for hole in "ABC":
                entries = int(hole == intended)
                crossings = int(hole == intended and passed)
                holes[hole] = {
                    "crossed": bool(crossings), "crossing_count": crossings,
                    "forward": {"entries": entries, "crossings": crossings, "aborted_entries": 0},
                    "reverse": {"entries": 0, "crossings": 0, "aborted_entries": 0},
                    "first_crossing": None,
                }
            summary = {
                "action_status": "SUCCEEDED" if passed else "TIMEOUT",
                "localization_valid": True, "localization_invalid_reasons": {},
                "gt_trajectory_samples": 2, "gt_z": {"min": 0.0, "max": 0.0},
                "hole_crossing": {"status": "EVALUATED", "holes": holes},
                "log_counts": {"smac_open_exhausted": 0, "trajectory_validation_failed": int(not passed)},
            }
            (out / "summary.json").write_text(json.dumps(summary))
            with (out / "gt_trajectory.csv").open("w", newline="") as handle:
                writer = csv.DictWriter(handle, fieldnames=["stamp", "x", "y", "z"])
                writer.writeheader()
                writer.writerows([{"stamp": 0, "x": 0, "y": 0, "z": 0}, {"stamp": 1, "x": 0, "y": 0, "z": 0}])
            with (out / "samples.csv").open("w", newline="") as handle:
                fields = ["stamp", "gt_x", "gt_y", "gt_speed", "anchor_error"]
                writer = csv.DictWriter(handle, fieldnames=fields)
                writer.writeheader()
                writer.writerow({"stamp": 0, "gt_x": 0, "gt_y": 0, "gt_speed": 0, "anchor_error": 0})
                writer.writerow({
                    "stamp": 1, "gt_x": 1 if passed else 0, "gt_y": 2 if passed else 0,
                    "gt_speed": 0.05, "anchor_error": 0.1,
                })
        """))
        self.environment = os.environ.copy()
        self.environment.update({
            "FAKE_WORKER": str(self.fake_worker),
            "FAKE_CALL_LOG": str(self.calls),
        })

    def tearDown(self):
        self.temporary.cleanup()

    def run_batch(self, *extra, check=True):
        command = [
            "/usr/bin/python3", str(CONTROLLER), "--spec", str(self.spec),
            "--out-root", str(self.batch), "--runner-script", str(self.fake_runner),
            "--min-disk-mb", "0", "--min-memory-mb", "0", *extra,
        ]
        return subprocess.run(
            command, cwd=ROOT, env=self.environment, text=True,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, check=check, timeout=30)

    def results(self):
        return {
            path.parent.name: json.loads(path.read_text())
            for path in self.batch.glob("scenarios/*/run_result.json")
        }

    def test_batch_resume_and_aggregate(self):
        first = self.run_batch("--max-runs", "2")
        self.assertIn('"executed_this_invocation": 2', first.stdout)
        second = self.run_batch("--resume")
        self.assertIn("RUN_SKIP pass_A", second.stdout)
        self.assertIn("RUN_SKIP fail_B", second.stdout)
        results = self.results()
        self.assertEqual(results["pass_A"]["verdict"], "VALID_PASS")
        self.assertEqual(results["fail_B"]["verdict"], "VALID_FAIL")
        self.assertEqual(results["infra_C"]["verdict"], "INFRA_INVALID")
        self.assertEqual(results["fail_B"]["primary_failure"], "TRAJECTORY_VALIDATION_FAILED")
        self.assertIsNone(results["pass_A"]["clean_pass"])
        summary = json.loads((self.batch / "summary.json").read_text())
        self.assertEqual(summary["total_runs"], 3)
        self.assertEqual(summary["valid_pass_runs"], 1)
        self.assertEqual(summary["by_intended_hole"]["A"]["task_pass_runs"], 1)
        self.assertEqual(summary["by_intended_hole"]["B"]["hole_entered_runs"], 1)
        self.assertEqual(summary["by_intended_hole"]["B"]["conditional_cross_rate"], 0.0)
        self.assertEqual(summary["by_intended_hole"]["C"]["infra_invalid_runs"], 1)
        calls = [json.loads(line) for line in self.calls.read_text().splitlines()]
        self.assertEqual(len(calls), 3)
        self.assertIn("物理碰撞：NOT_EVALUATED", (self.batch / "report.md").read_text())

    def test_outer_watchdog(self):
        spec = yaml.safe_load(self.spec.read_text())
        spec["scenarios"] = [dict(spec["scenarios"][2], name="slow_C")]
        self.spec.write_text(yaml.safe_dump(spec))
        output = self.run_batch("--scenario-timeout-sec", "1")
        self.assertIn("RUN_COMPLETE slow_C verdict=INFRA_INVALID", output.stdout)
        result = self.results()["slow_C"]
        self.assertEqual(result["runner_status"], "TIMEOUT")
        self.assertIn("outer watchdog", result["runner_error"])

    def test_wilson_interval(self):
        interval = wilson_interval(1, 2)
        self.assertAlmostEqual(interval[0], 0.0945312057, places=6)
        self.assertAlmostEqual(interval[1], 0.9054687943, places=6)
        self.assertIsNone(wilson_interval(0, 0))


if __name__ == "__main__":
    unittest.main()
