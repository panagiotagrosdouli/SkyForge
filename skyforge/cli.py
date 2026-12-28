"""Command-line interface for SkyForge."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import numpy as np

from .camera import CameraModel
from .config import ExperimentConfig, Vec3
from .experiment import run_experiment
from .io import write_poses_csv
from .planning import plan_lawnmower, plan_orbit
from .reconstruction import reconstruct_proxy, write_ply
from .report import create_report
from .sfm import reconstruct_sfm


def main() -> None:
    parser = argparse.ArgumentParser(prog="skyforge")
    sub = parser.add_subparsers(dest="command", required=True)
    run = sub.add_parser("experiment", help="run the deterministic baseline experiment")
    run.add_argument("--output", default="outputs/baseline")
    run.add_argument("--config")
    plan = sub.add_parser("plan", help="export a trajectory without running the experiment")
    plan.add_argument("--method", choices=["orbit", "lawnmower"], default="orbit")
    plan.add_argument("--output", default="outputs/plan/poses.csv")
    report = sub.add_parser("report", help="create a PNG report from results.json")
    report.add_argument("results")
    report.add_argument("--output", default="outputs/report.png")
    reconstruct = sub.add_parser("reconstruct", help="reconstruct a cloud from saved .npy frames")
    reconstruct.add_argument("frames", help="directory containing frame_*.npy")
    reconstruct.add_argument("--mode", choices=["proxy", "sfm"], default="proxy")
    reconstruct.add_argument("--output", default="outputs/reconstruction.ply")
    args = parser.parse_args()
    if args.command == "experiment":
        config = ExperimentConfig.load(args.config) if args.config else ExperimentConfig()
        print(json.dumps(run_experiment(config, Path(args.output)), indent=2))
    elif args.command == "plan":
        config = ExperimentConfig()
        poses = (
            plan_orbit(
                config.structure_center,
                config.orbit_radius,
                config.orbit_altitude,
                config.orbit_views,
            )
            if args.method == "orbit"
            else plan_lawnmower(config.scene_size, config.lawnmower_altitude, config.lawnmower_spacing)
        )
        print(write_poses_csv(poses, args.output))
    elif args.command == "report":
        print(create_report(args.results, args.output))
    else:
        paths = sorted(Path(args.frames).glob("frame_*.npy"))
        frames = [np.load(path) for path in paths]
        if args.mode == "proxy":
            poses = plan_orbit(Vec3(0, 0, 3), 8, 6, len(frames))
            cloud = reconstruct_proxy(frames, poses)
        else:
            cloud = reconstruct_sfm(frames, CameraModel())
        print(write_ply(cloud, args.output))


if __name__ == "__main__":
    main()
