"""Pinhole camera utilities shared by reconstruction backends."""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class CameraModel:
    width: int = 128
    height: int = 128
    fx: float = 100.0
    fy: float = 100.0
    cx: float | None = None
    cy: float | None = None

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0 or self.fx <= 0 or self.fy <= 0:
            raise ValueError("camera dimensions and focal lengths must be positive")

    @property
    def principal_point(self) -> tuple[float, float]:
        return (
            self.width / 2 if self.cx is None else self.cx,
            self.height / 2 if self.cy is None else self.cy,
        )

    @property
    def matrix(self) -> np.ndarray:
        cx, cy = self.principal_point
        return np.array([[self.fx, 0, cx], [0, self.fy, cy], [0, 0, 1]], dtype=float)

    def project(self, points_camera: np.ndarray) -> np.ndarray:
        points = np.asarray(points_camera, dtype=float)
        if points.ndim != 2 or points.shape[1] != 3:
            raise ValueError("points_camera must have shape (N, 3)")
        cx, cy = self.principal_point
        z = np.maximum(points[:, 2], 1e-9)
        return np.column_stack([self.fx * points[:, 0] / z + cx, self.fy * points[:, 1] / z + cy])
