"""Command-line interface for SkyForge."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from .config import ExperimentConfig
from .experiment import run_experiment


def main() -> None:
    parser = argparse.ArgumentParser(prog="skyforge")
    sub = parser.add_subparsers(dest="command", required=True)
    run = sub.add_parser("experiment", help="run the deterministic baseline experiment")
    run.add_argument("--output", default="outputs/baseline")
    run.add_argument("--config")
    args = parser.parse_args()
    config = ExperimentConfig.load(args.config) if args.config else ExperimentConfig()
    results = run_experiment(config, Path(args.output))
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
