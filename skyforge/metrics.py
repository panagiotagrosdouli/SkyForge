"""Evaluation metrics for planning and reconstruction experiments."""

from __future__ import annotations

import numpy as np

from .config import Pose, Vec3
from .planning import minimum_clearance, trajectory_length
from .flight import FlightResult


def evaluate_trajectory(poses: list[Pose], obstacle_center: Vec3, obstacle_radius: float) -> dict[str, float]:
    if len(poses) < 2:
        smoothness = 0.0
    else:
        yaws = np.unwrap([p.yaw for p in poses])
        smoothness = float(np.mean(np.abs(np.diff(yaws))))
    return {
        "waypoints": float(len(poses)),
        "path_length": trajectory_length(poses),
        "minimum_clearance": minimum_clearance(poses, obstacle_center, obstacle_radius),
        "mean_yaw_change": smoothness,
    }


def evaluate_point_cloud(points: np.ndarray) -> dict[str, float]:
    if len(points) == 0:
        return {"points": 0.0, "spread": 0.0, "color_variance": 0.0}
    xyz = points[:, :3]
    return {
        "points": float(len(points)),
        "spread": float(np.mean(np.linalg.norm(xyz - xyz.mean(axis=0), axis=1))),
        "color_variance": float(np.mean(np.var(points[:, 3:6], axis=0))),
    }


def evaluate_flight(result: FlightResult) -> dict[str, float]:
    return {
        "simulation_steps": float(len(result.states)),
        "simulation_duration": result.duration,
        "simulation_collision": float(result.collision),
        "simulation_completed": float(result.completed),
    }
