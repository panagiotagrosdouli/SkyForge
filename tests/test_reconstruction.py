import numpy as np

from skyforge.config import Pose, Vec3
from skyforge.reconstruction import reconstruct_proxy, write_ply


def test_proxy_reconstruction_shape_and_ply(tmp_path):
    frames = [np.zeros((16, 16, 3), dtype=np.uint8), np.ones((16, 16, 3), dtype=np.uint8) * 255]
    poses = [Pose(Vec3(0, 0, 5)), Pose(Vec3(1, 0, 5))]
    cloud = reconstruct_proxy(frames, poses)
    assert cloud.shape[1] == 6
    output = write_ply(cloud, tmp_path / "cloud.ply")
    assert output.exists()
    assert output.read_text().startswith("ply")
