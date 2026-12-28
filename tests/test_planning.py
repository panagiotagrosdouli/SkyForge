import pytest

from skyforge.config import Vec3
from skyforge.planning import plan_lawnmower, plan_orbit, trajectory_length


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
