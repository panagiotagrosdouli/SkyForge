"""End-to-end baseline experiment runner."""

from __future__ import annotations

import json
from pathlib import Path

from .config import ExperimentConfig
from .io import write_poses_csv
from .flight import KinematicUAVSimulator, SphereObstacle, write_telemetry_csv
from .metrics import evaluate_flight, evaluate_point_cloud, evaluate_trajectory
from .planning import plan_lawnmower, plan_orbit
from .reconstruction import reconstruct_proxy, write_ply
from .simulation import SyntheticScene, SyntheticSimulator


def run_experiment(config: ExperimentConfig, output_dir: str | Path) -> dict:
    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    scene = SyntheticScene(config.structure_center, config.structure_radius)
    simulator = SyntheticSimulator(scene)
    planners = {
        "orbit": plan_orbit(
            config.structure_center,
            config.orbit_radius,
            config.orbit_altitude,
            config.orbit_views,
        ),
        "lawnmower": plan_lawnmower(
            config.scene_size, config.lawnmower_altitude, config.lawnmower_spacing, config.structure_center.z
        ),
    }
    results: dict = {"config": config.to_dict(), "methods": {}}
    for name, poses in planners.items():
        flight = KinematicUAVSimulator(
            obstacles=[SphereObstacle(config.structure_center, config.structure_radius)]
        ).run(poses)
        write_poses_csv(poses, output / name / "poses.csv")
        write_telemetry_csv(flight, output / name / "telemetry.csv")
        simulator.capture(flight.poses, output / name / "frames")
        frames = [simulator.render(pose) for pose in flight.poses]
        cloud = reconstruct_proxy(frames, flight.poses)
        write_ply(cloud, output / f"{name}.ply")
        results["methods"][name] = {
            "trajectory": evaluate_trajectory(poses, config.structure_center, config.structure_radius),
            "flight": evaluate_flight(flight),
            "reconstruction": evaluate_point_cloud(cloud),
        }
    with (output / "metrics.csv").open("w", encoding="utf-8") as handle:
        handle.write(
            "method,path_length,minimum_clearance,mean_yaw_change,simulation_steps,"
            "simulation_duration,simulation_collision,simulation_completed,points,spread,color_variance\n"
        )
        for name, result in results["methods"].items():
            values = {**result["trajectory"], **result["flight"], **result["reconstruction"]}
            handle.write(
                f"{name},{values['path_length']},{values['minimum_clearance']},"
                f"{values['mean_yaw_change']},{values['simulation_steps']},"
                f"{values['simulation_duration']},{values['simulation_collision']},"
                f"{values['simulation_completed']},{values['points']},{values['spread']},"
                f"{values['color_variance']}\n"
            )
    (output / "results.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    return results
