"""Tests for the ZED's IMU in the boat's axes (usv_core.zed_axes)."""

import math

import pytest
from usv_core.zed_axes import roll_pitch_deg, to_boat, up_from_orientation, which_zed


def turned(axis, deg):
    """Return the orientation of a camera turned round one of its own axes."""
    s = math.sin(math.radians(deg) / 2)
    return tuple(s * a for a in axis) + (math.cos(math.radians(deg) / 2),)


def test_axes():
    assert to_boat((0, 0, 1)) == (1, 0, 0)          # ahead
    assert to_boat((1, 0, 0)) == (0, -1, 0)         # right = minus left
    assert to_boat((0, 1, 0)) == (0, 0, -1)         # down
    # Turning to port is + round up: - round the camera's down
    assert to_boat((0, -5, 0))[2] == 5


def test_level_as_measured():
    roll, pitch = roll_pitch_deg((0.0, -9.8, 0.2))
    assert roll == pytest.approx(0) and abs(pitch) < 1.5


@pytest.mark.parametrize('deg', [-20, 5, 30])
def test_roll_and_pitch_signs(deg):
    # + round the camera's ahead: its right goes down, starboard down
    assert roll_pitch_deg(up_from_orientation(turned((0, 0, 1), deg))) == \
        pytest.approx((deg, 0), abs=1e-6)
    # + round the camera's right: it looks up, bow up
    assert roll_pitch_deg(up_from_orientation(turned((1, 0, 0), deg))) == \
        pytest.approx((0, -deg), abs=1e-6)


def test_heading_does_not_matter():
    assert roll_pitch_deg(up_from_orientation(turned((0, 1, 0), 70))) == \
        pytest.approx((0, 0), abs=1e-6)


def test_the_only_zed_is_opened_without_a_number():
    assert which_zed([38590495]) == 0
    assert which_zed([]) == 0                             # the SDK says it did not open


def test_two_zeds_need_a_number():
    assert which_zed([38590495, 39364399], 39364399) == 39364399
    with pytest.raises(ValueError, match='38590495, 39364399'):
        which_zed([38590495, 39364399])


def test_a_zed_that_is_not_there_is_not_swapped_for_another():
    with pytest.raises(ValueError, match='no ZED 39364399'):
        which_zed([38590495], 39364399)


def test_the_turret_camera_is_never_taken_for_the_hulls():
    turret = 33281053
    assert which_zed([38590495, turret], turret=turret) == 38590495
    assert which_zed([turret, 39364399], turret=turret) == 39364399
    assert which_zed([38590495], turret=turret) == 0
    with pytest.raises(ValueError, match='no ZED for the hull'):
        which_zed([turret], turret=turret)
    with pytest.raises(ValueError, match='say which'):
        which_zed([38590495, 39364399, turret], turret=turret)
    assert which_zed([0, turret], turret, turret) == turret     # asked for by number
    assert which_zed([0, 38590495], turret=turret) == 38590495  # the turret's in use
