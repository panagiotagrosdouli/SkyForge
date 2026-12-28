"""A lightweight deterministic simulator used as a baseline before ROS integration."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path

import numpy as np

from .config import Pose, Vec3


@dataclass(frozen=True)
class SyntheticScene:
    center: Vec3 = field(default_factory=lambda: Vec3(0.0, 0.0, 3.0))
    radius: float = 2.5
    texture_frequency: float = 3.0


class SyntheticSimulator:
    """Renders small deterministic RGB frames from poses without requiring a GPU."""

    def __init__(self, scene: SyntheticScene | None = None, image_size: tuple[int, int] = (128, 128)):
        self.scene = scene or SyntheticScene()
        self.width, self.height = image_size

    def render(self, pose: Pose) -> np.ndarray:
        yy, xx = np.mgrid[0 : self.height, 0 : self.width]
        u = (xx / max(self.width - 1, 1)) * 2 - 1
        v = (yy / max(self.height - 1, 1)) * 2 - 1
        distance = math.sqrt(
            (pose.position.x - self.scene.center.x) ** 2
            + (pose.position.y - self.scene.center.y) ** 2
            + (pose.position.z - self.scene.center.z) ** 2
        )
        visibility = np.exp(-0.06 * distance) * (1.0 - 0.25 * np.sqrt(u * u + v * v))
        pattern = 0.5 + 0.5 * np.sin(
            self.scene.texture_frequency * (u * math.cos(pose.yaw) + v * math.sin(pose.yaw))
        )
        red = np.clip(255 * visibility * (0.45 + 0.55 * pattern), 0, 255)
        green = np.clip(255 * visibility * (0.65 - 0.25 * pattern), 0, 255)
        blue = np.clip(255 * visibility * (0.35 + 0.35 * (1 - pattern)), 0, 255)
        return np.stack([red, green, blue], axis=-1).astype(np.uint8)

    def capture(self, poses: list[Pose], output_dir: str | Path) -> list[Path]:
        output = Path(output_dir)
        output.mkdir(parents=True, exist_ok=True)
        paths: list[Path] = []
        for index, pose in enumerate(poses):
            frame = self.render(pose)
            path = output / f"frame_{index:04d}.npy"
            np.save(path, frame)
            paths.append(path)
        return paths
