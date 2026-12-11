#!/usr/bin/env python3

import argparse
import json
from pathlib import Path

from batch_results import load_run_results, write_batch_outputs


def main():
    parser = argparse.ArgumentParser(description="Aggregate completed randomized navigation runs")
    parser.add_argument("--root", required=True)
    args = parser.parse_args()
    root = Path(args.root)
    results = load_run_results(root)
    summary = write_batch_outputs(root, results)
    print(json.dumps({
        "root": str(root),
        "total_runs": summary["total_runs"],
        "valid_runs": summary["valid_runs"],
        "infra_invalid_runs": summary["infra_invalid_runs"],
        "valid_pass_runs": summary["valid_pass_runs"],
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
