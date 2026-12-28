from skyforge.config import Pose, Vec3
from skyforge.flight import KinematicUAVSimulator, SphereObstacle


def test_kinematic_flight_reaches_waypoint():
    result = KinematicUAVSimulator(dt=0.1, max_speed=1.0).run(
        [Pose(Vec3(0, 0, 1)), Pose(Vec3(1, 0, 1))]
    )
    assert result.completed
    assert not result.collision
    assert result.duration > 0


def test_kinematic_flight_stops_on_collision():
    result = KinematicUAVSimulator(
        obstacles=[SphereObstacle(Vec3(0.5, 0, 1), 0.3)],
        dt=0.1,
        max_speed=1.0,
    ).run([Pose(Vec3(0, 0, 1)), Pose(Vec3(1, 0, 1))])
    assert result.collision
    assert not result.completed
