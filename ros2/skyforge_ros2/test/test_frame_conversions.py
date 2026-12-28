from skyforge_ros2.px4_pose_bridge_node import _matrix_to_quat, _quat_to_matrix


def test_identity_quaternion_round_trip():
    matrix = _quat_to_matrix(1.0, 0.0, 0.0, 0.0)
    x, y, z, w = _matrix_to_quat(matrix)
    assert abs(x) < 1e-9
    assert abs(y) < 1e-9
    assert abs(z) < 1e-9
    assert abs(w - 1.0) < 1e-9
