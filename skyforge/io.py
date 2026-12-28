"""Small interchange helpers for poses and experiment artifacts."""

from __future__ import annotations

import csv
from pathlib import Path

from .config import Pose


def write_poses_csv(poses: list[Pose], path: str | Path) -> Path:
    output = Path(path)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["index", "x", "y", "z", "yaw", "pitch", "roll"])
        for index, pose in enumerate(poses):
            writer.writerow([
                index, pose.position.x, pose.position.y, pose.position.z,
                pose.yaw, pose.pitch, pose.roll,
            ])
    return output
