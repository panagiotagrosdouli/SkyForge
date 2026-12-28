import pytest

from skyforge.config import Pose, Vec3
from skyforge.flight import SphereObstacle
from skyforge.planning import (
    avoid_spherical_obstacles,
    plan_lawnmower,
    plan_orbit,
    trajectory_length,
)


def test_orbit_is_closed_in_angle_and_has_requested_views():
    poses = plan_orbit(Vec3(0, 0, 3), radius=8, altitude=6, views=12)
    assert len(poses) == 12
    assert all(p.position.z == 6 for p in poses)
    assert trajectory_length(poses) > 0


def test_lawnmower_has_alternating_rows():
    poses = plan_lawnmower((10, 10), altitude=8, spacing=2)
    assert len(poses) >= 10
    assert poses[0].position.y < poses[1].position.y


def test_invalid_orbit_rejected():
    with pytest.raises(ValueError):
        plan_orbit(Vec3(0, 0, 0), radius=0, altitude=3, views=10)


def test_obstacle_avoidance_inserts_clear_overflight():
    poses = [
        Pose(Vec3(0, 0, 1)),
        Pose(Vec3(2, 0, 1)),
    ]
    avoided = avoid_spherical_obstacles(
        poses, [SphereObstacle(Vec3(1, 0, 1), 0.3)], safety_margin=0.2
    )
    assert len(avoided) == 4
    assert max(p.position.z for p in avoided) > 1.5
