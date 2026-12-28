"""Deterministic kinematic UAV flight simulation and telemetry."""

from __future__ import annotations

from dataclasses import dataclass
import csv
import math
from pathlib import Path

import numpy as np

from .config import Pose, Vec3


@dataclass(frozen=True)
class SphereObstacle:
    center: Vec3
    radius: float


@dataclass(frozen=True)
class FlightState:
    step: int
    time: float
    pose: Pose
    target_index: int
    collision: bool
    reached_target: bool


@dataclass
class FlightResult:
    states: list[FlightState]
    collision: bool
    completed: bool

    @property
    def poses(self) -> list[Pose]:
        return [state.pose for state in self.states]

    @property
    def duration(self) -> float:
        return self.states[-1].time if self.states else 0.0


class KinematicUAVSimulator:
    """Waypoint-following simulator with bounded velocity and spherical collisions.

    This is a deterministic software-in-the-loop simulator. It models the UAV as a point
    with a configurable safety radius; it is intentionally easy to replace with a ROS 2,
    AirSim or Isaac Sim backend later.
    """

    def __init__(
        self,
        dt: float = 0.1,
        max_speed: float = 2.0,
        uav_radius: float = 0.25,
        target_tolerance: float = 0.15,
        max_steps_per_waypoint: int = 5000,
        obstacles: list[SphereObstacle] | None = None,
    ):
        if dt <= 0 or max_speed <= 0 or uav_radius < 0 or target_tolerance <= 0:
            raise ValueError("dt, max_speed and target_tolerance must be positive")
        self.dt = dt
        self.max_speed = max_speed
        self.uav_radius = uav_radius
        self.target_tolerance = target_tolerance
        self.max_steps_per_waypoint = max_steps_per_waypoint
        self.obstacles = obstacles or []

    def _collision(self, position: np.ndarray) -> bool:
        return any(
            np.linalg.norm(position - np.array(obstacle.center.as_tuple()))
            <= obstacle.radius + self.uav_radius
            for obstacle in self.obstacles
        )

    def run(self, waypoints: list[Pose]) -> FlightResult:
        if not waypoints:
            return FlightResult([], collision=False, completed=True)
        current = np.array(waypoints[0].position.as_tuple(), dtype=float)
        states: list[FlightState] = []
        time = 0.0
        step = 0
        collision = self._collision(current)
        states.append(FlightState(step, time, waypoints[0], 0, collision, True))
        if collision:
            return FlightResult(states, collision=True, completed=False)
        for target_index, target in enumerate(waypoints[1:], start=1):
            goal = np.array(target.position.as_tuple(), dtype=float)
            for _ in range(self.max_steps_per_waypoint):
                delta = goal - current
                distance = float(np.linalg.norm(delta))
                if distance <= self.target_tolerance:
                    states.append(
                        FlightState(
                            step, time, Pose(Vec3(*current), target.yaw, target.pitch, target.roll),
                            target_index, False, True,
                        )
                    )
                    break
                direction = delta / distance
                current = current + direction * min(self.max_speed * self.dt, distance)
                time += self.dt
                step += 1
                pose = Pose(
                    Vec3(*current),
                    yaw=math.atan2(direction[1], direction[0]),
                    pitch=target.pitch,
                    roll=target.roll,
                )
                collision = self._collision(current)
                states.append(FlightState(step, time, pose, target_index, collision, False))
                if collision:
                    return FlightResult(states, collision=True, completed=False)
            else:
                return FlightResult(states, collision=False, completed=False)
        return FlightResult(states, collision=False, completed=True)


def write_telemetry_csv(result: FlightResult, path: str | Path) -> Path:
    output = Path(path)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow([
            "step", "time", "x", "y", "z", "yaw", "pitch", "roll",
            "target_index", "collision", "reached_target",
        ])
        for state in result.states:
            writer.writerow([
                state.step, state.time, state.pose.position.x, state.pose.position.y,
                state.pose.position.z, state.pose.yaw, state.pose.pitch, state.pose.roll,
                state.target_index, state.collision, state.reached_target,
            ])
    return output
