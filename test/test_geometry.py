import math
import pytest

from auv_turtle_artist.geometry import (
    clamp_follower_command,
    compute_percent_complete,
    compute_travel_duration,
    compute_turn_angle,
    get_shape_spec,
)


def test_get_shape_spec_valid():
    sides_sq, angle_sq = get_shape_spec("square")
    assert sides_sq == 4
    assert math.isclose(angle_sq, math.pi / 2.0, rel_tol=1e-6)

    sides_tri, angle_tri = get_shape_spec("Triangle")
    assert sides_tri == 3
    assert math.isclose(angle_tri, (2.0 * math.pi) / 3.0, rel_tol=1e-6)


def test_get_shape_spec_invalid():
    with pytest.raises(ValueError):
        get_shape_spec("hexagon")


def test_compute_turn_angle_and_duration():
    assert math.isclose(compute_turn_angle(4), math.pi / 2.0)
    assert math.isclose(compute_travel_duration(4.0, 2.0), 2.0)
    with pytest.raises(ValueError):
        compute_travel_duration(2.0, 0.0)


def test_compute_percent_complete():
    assert math.isclose(compute_percent_complete(0, 0.0, 4), 0.0)
    assert math.isclose(compute_percent_complete(2, 0.0, 4), 50.0)
    assert math.isclose(compute_percent_complete(4, 0.0, 4), 100.0)


def test_clamp_follower_command_standoff():
    lin, ang, dist = clamp_follower_command(
        dx=3.0,
        dy=0.0,
        standoff=1.5,
        kp_linear=1.5,
        kp_angular=4.0,
        max_linear=2.0,
        max_angular=3.0,
    )
    assert math.isclose(dist, 3.0)
    assert lin > 0.0
    assert lin <= 2.0
    assert math.isclose(ang, 0.0, abs_tol=1e-6)

    lin_at_standoff, _, _ = clamp_follower_command(
        dx=1.5,
        dy=0.0,
        standoff=1.5,
        kp_linear=1.5,
        kp_angular=4.0,
        max_linear=2.0,
        max_angular=3.0,
    )
    assert lin_at_standoff == 0.0