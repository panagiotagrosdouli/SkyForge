"""Optional RGB-only structure-from-motion baseline using OpenCV."""

from __future__ import annotations

from typing import Sequence
import numpy as np

from .camera import CameraModel


def reconstruct_sfm(
    frames: Sequence[np.ndarray], camera: CameraModel, max_features: int = 1500
) -> np.ndarray:
    """Estimate a colored point cloud from consecutive RGB frames.

    The implementation intentionally uses a transparent two-view pipeline: ORB features,
    descriptor matching, essential matrix estimation, pose recovery and triangulation.
    Returned coordinates are in the first camera frame and have no global metric scale.
    """
    try:
        import cv2
    except ImportError as exc:  # pragma: no cover - optional dependency
        raise RuntimeError("RGB SfM requires optional dependency: pip install opencv-python") from exc
    if len(frames) < 2:
        raise ValueError("at least two RGB frames are required")
    first, second = np.asarray(frames[0]), np.asarray(frames[1])
    if first.ndim != 3 or second.ndim != 3 or first.shape[2] != 3 or second.shape[2] != 3:
        raise ValueError("frames must be RGB arrays with shape (H, W, 3)")
    gray_a = cv2.cvtColor(first, cv2.COLOR_RGB2GRAY)
    gray_b = cv2.cvtColor(second, cv2.COLOR_RGB2GRAY)
    detector = cv2.ORB_create(nfeatures=max_features)
    key_a, desc_a = detector.detectAndCompute(gray_a, None)
    key_b, desc_b = detector.detectAndCompute(gray_b, None)
    if desc_a is None or desc_b is None:
        return np.empty((0, 6), dtype=float)
    matches = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(desc_a, desc_b)
    matches = sorted(matches, key=lambda match: match.distance)
    if len(matches) < 8:
        return np.empty((0, 6), dtype=float)
    points_a = np.float32([key_a[m.queryIdx].pt for m in matches])
    points_b = np.float32([key_b[m.trainIdx].pt for m in matches])
    essential, _ = cv2.findEssentialMat(points_a, points_b, camera.matrix, method=cv2.RANSAC)
    if essential is None:
        return np.empty((0, 6), dtype=float)
    _, rotation, translation, mask = cv2.recoverPose(essential, points_a, points_b, camera.matrix)
    projection_a = camera.matrix @ np.hstack([np.eye(3), np.zeros((3, 1))])
    projection_b = camera.matrix @ np.hstack([rotation, translation])
    homogeneous = cv2.triangulatePoints(projection_a, projection_b, points_a.T, points_b.T)
    xyz = (homogeneous[:3] / np.maximum(homogeneous[3:], 1e-9)).T
    inliers = mask.ravel().astype(bool)
    xyz = xyz[inliers]
    sampled = np.clip(
        np.round(points_a[inliers]).astype(int),
        [0, 0],
        [first.shape[1] - 1, first.shape[0] - 1],
    )
    colors = first[sampled[:, 1], sampled[:, 0]].astype(float) / 255.0
    finite = np.isfinite(xyz).all(axis=1)
    return np.column_stack([xyz[finite], colors[finite]])
