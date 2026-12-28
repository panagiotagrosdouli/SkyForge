"""Typed configuration and geometry primitives used across the project."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class Vec3:
    x: float
    y: float
    z: float

    def as_tuple(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.z)


@dataclass(frozen=True)
class Pose:
    position: Vec3
    yaw: float = 0.0
    pitch: float = 0.0
    roll: float = 0.0


@dataclass
class ExperimentConfig:
    scene_size: tuple[float, float] = (20.0, 20.0)
    structure_center: Vec3 = field(default_factory=lambda: Vec3(0.0, 0.0, 3.0))
    structure_radius: float = 2.5
    orbit_radius: float = 8.0
    orbit_altitude: float = 6.0
    orbit_views: int = 24
    lawnmower_spacing: float = 2.0
    lawnmower_altitude: float = 8.0
    seed: int = 7

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    def save(self, path: str | Path) -> None:
        Path(path).write_text(json.dumps(self.to_dict(), indent=2), encoding="utf-8")

    @classmethod
    def load(cls, path: str | Path) -> "ExperimentConfig":
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        raw["structure_center"] = Vec3(**raw["structure_center"])
        return cls(**raw)
