"""Baseline point-cloud reconstruction and optional Open3D export."""

from __future__ import annotations

from pathlib import Path
from typing import Iterable

import numpy as np

from .config import Pose


def reconstruct_proxy(frames: Iterable[np.ndarray], poses: Iterable[Pose]) -> np.ndarray:
    """Build a reproducible colored proxy point cloud from image samples and camera poses.

    This is deliberately a baseline, not a claim of metric SfM. Replace this function with
    COLMAP/Open3D/NeRF integration when calibrated images and a simulator are available.
    """
    points: list[np.ndarray] = []
    for frame, pose in zip(frames, poses):
        h, w, _ = frame.shape
        yy, xx = np.mgrid[0:h:8, 0:w:8]
        colors = frame[yy, xx].reshape(-1, 3).astype(float) / 255.0
        local_x = (xx.reshape(-1) / max(w - 1, 1) - 0.5) * 2.0
        local_y = (yy.reshape(-1) / max(h - 1, 1) - 0.5) * 2.0
        scale = 1.0 + 0.15 * colors.mean(axis=1)
        cloud = np.column_stack(
            [pose.position.x + local_x * scale, pose.position.y + local_y * scale, pose.position.z - scale]
        )
        points.append(np.column_stack([cloud, colors]))
    return np.vstack(points) if points else np.empty((0, 6), dtype=float)


def write_ply(points: np.ndarray, path: str | Path) -> Path:
    """Write an Nx6 XYZRGB array to an ASCII PLY file."""
    points = np.asarray(points)
    if points.ndim != 2 or points.shape[1] != 6:
        raise ValueError("points must have shape (N, 6): XYZ and RGB in [0, 1]")
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        handle.write("ply\nformat ascii 1.0\n")
        handle.write(f"element vertex {len(points)}\n")
        for name in ("x", "y", "z"):
            handle.write(f"property float {name}\n")
        for name in ("red", "green", "blue"):
            handle.write(f"property uchar {name}\n")
        handle.write("end_header\n")
        for x, y, z, r, g, b in points:
            handle.write(f"{x:.6f} {y:.6f} {z:.6f} {int(r*255)} {int(g*255)} {int(b*255)}\n")
    return path
