import numpy as np

from skyforge.config import Pose, Vec3
from skyforge.reconstruction import reconstruct_proxy, write_ply
from skyforge.camera import CameraModel


def test_proxy_reconstruction_shape_and_ply(tmp_path):
    frames = [np.zeros((16, 16, 3), dtype=np.uint8), np.ones((16, 16, 3), dtype=np.uint8) * 255]
    poses = [Pose(Vec3(0, 0, 5)), Pose(Vec3(1, 0, 5))]
    cloud = reconstruct_proxy(frames, poses)
    assert cloud.shape[1] == 6
    output = write_ply(cloud, tmp_path / "cloud.ply")
    assert output.exists()
    assert output.read_text().startswith("ply")


def test_camera_projection():
    camera = CameraModel(width=100, height=80, fx=50, fy=50)
    projected = camera.project(np.array([[0.0, 0.0, 1.0]]))
    assert projected.shape == (1, 2)
    assert np.allclose(projected[0], [50, 40])
