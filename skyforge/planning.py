"""Deterministic viewpoint and trajectory planners."""

from __future__ import annotations

import math
from typing import Iterable

import numpy as np

from .config import Pose, Vec3


def _obstacle_geometry(obstacle: object) -> tuple[Vec3, float]:
    """Accept a SphereObstacle or a ``(center, radius)`` pair."""
    if hasattr(obstacle, "center") and hasattr(obstacle, "radius"):
        return obstacle.center, float(obstacle.radius)
    center, radius = obstacle  # type: ignore[misc]
    return center, float(radius)


def _segment_intersects_sphere(
    start: np.ndarray, end: np.ndarray, center: np.ndarray, radius: float
) -> bool:
    segment = end - start
    length_squared = float(np.dot(segment, segment))
    if length_squared == 0.0:
        return float(np.linalg.norm(start - center)) <= radius
    projection = float(np.dot(center - start, segment) / length_squared)
    closest = start + np.clip(projection, 0.0, 1.0) * segment
    return float(np.linalg.norm(closest - center)) <= radius


def avoid_spherical_obstacles(
    poses: Iterable[Pose], obstacles: Iterable[object], safety_margin: float = 0.5
) -> list[Pose]:
    """Insert conservative overflight waypoints for intersecting sphere segments.

    This is a deterministic local planner for the software baseline. It assumes
    that segment endpoints are outside the inflated obstacle and routes an
    intersecting segment above the obstacle. Real PX4 missions should replace
    this with a 3-D occupancy-map planner and a certified flight controller.
    """
    if safety_margin < 0:
        raise ValueError("safety_margin must be non-negative")
    planned = list(poses)
    for obstacle in obstacles:
        center_vec, obstacle_radius = _obstacle_geometry(obstacle)
        center = np.array(center_vec.as_tuple(), dtype=float)
        inflated_radius = obstacle_radius + safety_margin
        updated: list[Pose] = [planned[0]] if planned else []
        for target in planned[1:]:
            start = updated[-1]
            start_position = np.array(start.position.as_tuple(), dtype=float)
            target_position = np.array(target.position.as_tuple(), dtype=float)
            if _segment_intersects_sphere(
                start_position, target_position, center, inflated_radius
            ):
                if (
                    np.linalg.norm(start_position - center) <= inflated_radius
                    or np.linalg.norm(target_position - center) <= inflated_radius
                ):
                    raise ValueError("obstacle avoidance requires endpoints outside obstacles")
                safe_z = max(
                    start.position.z,
                    target.position.z,
                    center_vec.z + inflated_radius + safety_margin,
                )
                updated.append(
                    Pose(Vec3(start.position.x, start.position.y, safe_z), start.yaw, start.pitch, start.roll)
                )
                updated.append(
                    Pose(Vec3(target.position.x, target.position.y, safe_z), target.yaw, target.pitch, target.roll)
                )
            updated.append(target)
        planned = updated
    return planned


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
