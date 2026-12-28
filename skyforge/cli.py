"""Command-line interface for SkyForge."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import numpy as np

from .camera import CameraModel
from .config import ExperimentConfig, Vec3
from .experiment import run_experiment
from .flight import KinematicUAVSimulator, SphereObstacle, write_telemetry_csv
from .io import write_poses_csv
from .planning import avoid_spherical_obstacles, plan_lawnmower, plan_orbit
from .reconstruction import reconstruct_proxy, write_ply
from .report import create_report
from .simulation import SyntheticScene, SyntheticSimulator
from .sfm import reconstruct_sfm
from .video import simulate_to_video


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
    simulate = sub.add_parser("simulate", help="fly a planned trajectory and save telemetry/frames")
    simulate.add_argument("--method", choices=["orbit", "lawnmower"], default="orbit")
    simulate.add_argument("--output", default="outputs/simulation")
    simulate.add_argument("--speed", type=float, default=2.0)
    simulate.add_argument(
        "--avoid-obstacles",
        action="store_true",
        help="insert conservative overflight waypoints around spherical obstacles",
    )
    video = sub.add_parser("video", help="render a 3D MP4 of the simulated flight")
    video.add_argument("--method", choices=["orbit", "lawnmower"], default="orbit")
    video.add_argument("--output", default="outputs/videos/orbit_simulation.mp4")
    video.add_argument("--speed", type=float, default=2.0)
    video.add_argument("--fps", type=int, default=20)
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
    elif args.command == "reconstruct":
        paths = sorted(Path(args.frames).glob("frame_*.npy"))
        if not paths:
            raise SystemExit(f"No frame_*.npy files found in {args.frames}")
        frames = [np.load(path) for path in paths]
        if args.mode == "proxy":
            poses = plan_orbit(Vec3(0, 0, 3), 8, 6, len(frames))
            cloud = reconstruct_proxy(frames, poses)
        else:
            cloud = reconstruct_sfm(frames, CameraModel())
        print(write_ply(cloud, args.output))
    elif args.command == "simulate":
        config = ExperimentConfig()
        waypoints = (
            plan_orbit(config.structure_center, config.orbit_radius, config.orbit_altitude, config.orbit_views)
            if args.method == "orbit"
            else plan_lawnmower(config.scene_size, config.lawnmower_altitude, config.lawnmower_spacing)
        )
        output = Path(args.output)
        result = KinematicUAVSimulator(
            max_speed=args.speed,
            obstacles=[SphereObstacle(config.structure_center, config.structure_radius)],
        ).run(
            avoid_spherical_obstacles(
                waypoints,
                [SphereObstacle(config.structure_center, config.structure_radius)],
            )
            if args.avoid_obstacles
            else waypoints
        )
        write_telemetry_csv(result, output / "telemetry.csv")
        scene = SyntheticScene(config.structure_center, config.structure_radius)
        frame_paths = SyntheticSimulator(scene).capture(result.poses, output / "frames")
        print(json.dumps({
            "completed": result.completed,
            "collision": result.collision,
            "steps": len(result.states),
            "duration": result.duration,
            "telemetry": str(output / "telemetry.csv"),
            "frames": str(frame_paths[0].parent) if frame_paths else str(output / "frames"),
            "frame_count": len(frame_paths),
        }, indent=2))
    else:
        print(simulate_to_video(args.method, args.output, speed=args.speed, fps=args.fps))


if __name__ == "__main__":
    main()
