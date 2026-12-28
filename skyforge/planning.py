"""Deterministic viewpoint and trajectory planners."""

from __future__ import annotations

import math
from typing import Iterable

import numpy as np

from .config import Pose, Vec3


def _look_at(position: np.ndarray, target: np.ndarray) -> float:
    direction = target[:2] - position[:2]
    return float(math.atan2(direction[1], direction[0]))


def plan_orbit(
    center: Vec3,
    radius: float,
    altitude: float,
    views: int,
    phase: float = 0.0,
) -> list[Pose]:
    """Create a circular inspection trajectory facing the structure center."""
    if radius <= 0 or altitude <= 0 or views < 3:
        raise ValueError("radius and altitude must be positive and views must be >= 3")
    target = np.array(center.as_tuple(), dtype=float)
    poses: list[Pose] = []
    for angle in np.linspace(phase, phase + 2 * math.pi, views, endpoint=False):
        position = np.array(
            [center.x + radius * math.cos(angle), center.y + radius * math.sin(angle), altitude]
        )
        poses.append(Pose(Vec3(*position), yaw=_look_at(position, target)))
    return poses


def plan_lawnmower(
    scene_size: tuple[float, float], altitude: float, spacing: float, target_z: float = 0.0
) -> list[Pose]:
    """Create a boustrophedon scan over a rectangular scene."""
    width, height = scene_size
    if min(width, height, altitude, spacing) <= 0:
        raise ValueError("scene dimensions, altitude and spacing must be positive")
    xs = np.arange(-width / 2, width / 2 + spacing / 2, spacing)
    poses: list[Pose] = []
    for row, x in enumerate(xs):
        ys = [-height / 2, height / 2] if row % 2 == 0 else [height / 2, -height / 2]
        for y in ys:
            position = np.array([x, y, altitude], dtype=float)
            poses.append(Pose(Vec3(*position), yaw=_look_at(position, np.array([0, 0, target_z]))))
    return poses


def trajectory_length(poses: Iterable[Pose]) -> float:
    points = [np.array(p.position.as_tuple(), dtype=float) for p in poses]
    if len(points) < 2:
        return 0.0
    return float(sum(np.linalg.norm(b - a) for a, b in zip(points, points[1:])))


def minimum_clearance(poses: Iterable[Pose], obstacle_center: Vec3, obstacle_radius: float) -> float:
    center = np.array(obstacle_center.as_tuple(), dtype=float)
    distances = [np.linalg.norm(np.array(p.position.as_tuple()) - center) for p in poses]
    return float(min(distances) - obstacle_radius)


def collision_indices(poses: Iterable[Pose], obstacle_center: Vec3, obstacle_radius: float) -> list[int]:
    """Return waypoint indices inside a spherical obstacle safety boundary."""
    center = np.array(obstacle_center.as_tuple(), dtype=float)
    return [
        index
        for index, pose in enumerate(poses)
        if np.linalg.norm(np.array(pose.position.as_tuple(), dtype=float) - center) <= obstacle_radius
    ]
